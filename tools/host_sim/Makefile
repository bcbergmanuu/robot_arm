# Host simulator: the firmware's joint_seq.c / joint_ctrl.c and pid_ctrl, built for a PC.
# pid_ctrl comes from the component manager's download (run "idf.py build" once in the project),
# or point PID_CTRL at another copy:  make PID_CTRL=/path/to/pid_ctrl
PID_CTRL ?= ../../managed_components/espressif__pid_ctrl
CFLAGS   ?= -O2 -Wall -Wextra

SRCS = host_sim.c ../../main/joint_seq.c ../../main/joint_ctrl.c $(PID_CTRL)/src/pid_ctrl.c

host_sim: $(SRCS) ../../main/joint_config.h ../../main/joint_seq.h ../../main/joint_ctrl.h
	$(CC) $(CFLAGS) -std=c11 -Istub -I../../main -I$(PID_CTRL)/include -o $@ $(SRCS) -lm

clean:
	rm -f host_sim

.PHONY: clean
