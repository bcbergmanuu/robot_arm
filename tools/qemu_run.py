"""Run the built firmware in QEMU (emulated ESP32-S3) and script its serial console.

Needs the ESP-IDF environment (export.ps1 / export.sh) and QEMU:
    python $IDF_PATH/tools/idf_tools.py install qemu-xtensa

usage: python tools/qemu_run.py <build_dir> <seconds> [at_seconds:chars ...]
example (arm with 'g' two seconds after boot, run for 20 s):
    idf.py build && python tools/qemu_run.py build 20 "2:g"

Prints everything the firmware writes, each line prefixed with the time since boot. QEMU emulates the CPU,
timers and flash, but not the motor, the encoder signal (the count stays 0) or the ADS1015 (it reports an init
error; set JOINT_ADC_STALE_MS and JOINT_ADC_TRIP to 0 to get past the adc_stale trip). GPIO 0 reads low.
Its timing is not real time: ticks arrive irregularly, so don't judge timing from it.
"""
import json, os, socket, subprocess, sys, time

sys.path.insert(0, os.path.join(os.environ['IDF_PATH'], 'tools'))
from idf_py_actions.qemu_ext import QEMU_TARGETS  # noqa: E402

build, total = os.path.abspath(sys.argv[1]), float(sys.argv[2])
sends = []
for a in sys.argv[3:]:
    t, s = a.split(':', 1)
    sends.append((float(t), s))

with open(os.path.join(build, 'config', 'sdkconfig.json')) as f:
    flash_size = json.load(f)['ESPTOOLPY_FLASHSIZE']
flash = os.path.join(build, 'qemu_flash.bin')
efuse = os.path.join(build, 'qemu_efuse.bin')
subprocess.check_call([sys.executable, '-m', 'esptool', '--chip=esp32s3', 'merge-bin', f'--output={flash}',
                       f'--pad-to-size={flash_size}', '@flash_args'], cwd=build, stdout=subprocess.DEVNULL)
with open(efuse, 'wb') as f:
    f.write(QEMU_TARGETS['esp32s3'].default_efuse)

port = 5560
args = ['qemu-system-xtensa'] + '-M esp32s3 -m 32M'.split() + [
    '-drive', f'file={flash},if=mtd,format=raw',
    '-drive', f'file={efuse},if=none,format=raw,id=efuse',
    '-global', 'driver=nvram.esp32s3.efuse,property=drive,value=efuse',
    '-global', 'driver=timer.esp32s3.timg,property=wdt_disable,value=true',
    '-nic', 'user,model=open_eth', '-nographic', '-monitor', 'none',
    '-serial', f'tcp::{port},server']
q = subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
for _ in range(100):
    try:
        s = socket.create_connection(('localhost', port))
        break
    except OSError:
        time.sleep(0.1)
else:
    print('QEMU did not open its serial port:', q.stderr.read().decode(errors='replace'))
    q.kill()
    sys.exit(1)

s.settimeout(0.05)
t0 = time.time()
buf = b''
try:
    while time.time() - t0 < total:
        now = time.time() - t0
        while sends and sends[0][0] <= now:
            _, chars = sends.pop(0)
            print(f'{now:7.2f}  >>> typed {chars!r}', flush=True)
            s.sendall(chars.encode())
        try:
            data = s.recv(65536)
            if not data:
                break
            buf += data
        except socket.timeout:
            pass
        while b'\n' in buf:
            line, buf = buf.split(b'\n', 1)
            line = line.decode(errors='replace').rstrip('\r')
            if line.strip():
                print(f'{time.time() - t0:7.2f}  {line}', flush=True)
finally:
    s.close()
    q.kill()
