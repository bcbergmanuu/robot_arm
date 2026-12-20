# Host simulator and unit tests: the firmware's own joint_seq.c and joint_ctrl.c, built for a PC.
#   make          builds host_sim
#   make test     builds and runs the unit tests (test_joint.c)
# Any C11 compiler works: CC=gcc, CC=clang, or CC="zig cc" on Windows.
CFLAGS ?= -O2 -Wall -Wextra

SRCS = ../../main/joint_seq.c ../../main/joint_ctrl.c
HDRS = ../../main/joint_config.h ../../main/joint_seq.h ../../main/joint_ctrl.h

host_sim: host_sim.c $(SRCS) $(HDRS)
	$(CC) $(CFLAGS) -std=c11 -Istub -I../../main -o $@ host_sim.c $(SRCS) -lm

test_joint: test_joint.c $(SRCS) $(HDRS)
	$(CC) $(CFLAGS) -std=c11 -Istub -I../../main -o $@ test_joint.c $(SRCS) -lm

test: test_joint
	./test_joint

clean:
	rm -f host_sim test_joint

.PHONY: test clean
