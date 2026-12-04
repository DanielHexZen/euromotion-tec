# Host unit tests for the pure modules (REQ-TST-01). `make -C test`
CC      ?= cc
CORE    := ../Challenge_TestHC/Core
SRC     := $(CORE)/Src
CFLAGS  := -std=gnu11 -Wall -Wextra -Wdouble-promotion -Wconversion -Wshadow -Wsign-compare -Werror -g -O1 \
           -fsanitize=address,undefined -fno-sanitize-recover=undefined -D__MAIN_H -include stubs/host_types.h -I$(CORE)/Inc -I. -DMAP_COURSE=course_rect10 -DEKF_BG_DRIVE=0.0f -DODO_CRAB=0.0f
PURE    := par prof whl drv fmt proto console att ekf imu_yaw gnd lat fwd evd map nav msn course_rect10 course_jardin tlm_pure
OBJ     := $(addprefix $(SRC)/,$(addsuffix .c,$(PURE))) sim_plant.c replay.c test_main.c \
           t_crc.c t_fmt.c t_par.c t_prof.c t_whl_law.c t_drv_move.c t_con.c t_sched.c \
           t_att.c t_cobs.c t_proto_msgs.c t_tlm.c t_ekf_static.c t_ekf_slip.c t_ekf_gate.c t_ekf_sf_q.c t_ekf_jacobians.c \
           t_ekf_backshift.c t_ekf_line.c t_ekf_pred.c t_imu_yaw.c t_gnd.c t_fwd.c \
           t_drv_vel.c t_map.c t_nav.c t_msn.c t_lat_tilt.c t_edge_aid.c t_lat.c t_lm_aid.c t_backlash.c t_enc_est.c t_replay.c \
           t_evd.c t_fwd_zones.c

SIL_OBJ := $(addprefix $(SRC)/,$(addsuffix .c,par fmt prof whl drv att ekf imu_yaw gnd lat fwd evd map nav msn course_rect10 course_jardin)) sim_plant.c sim_vehicle.c

LINK    := $(addprefix $(SRC)/,tlm.c tlm_pure.c proto.c par.c fmt.c) t_tlm_link.c

REPLAY_OBJ := $(filter-out sim_plant.c sim_vehicle.c,$(SIL_OBJ)) replay.c

test: t_all t_link sim_vehicle replay
	./t_all
	./t_link
	./sim_vehicle

sim_vehicle: $(SIL_OBJ) $(wildcard $(CORE)/Inc/*.h) $(wildcard *.h)
	$(CC) $(CFLAGS) $(SIL_OBJ) -lm -o $@

replay: $(REPLAY_OBJ) $(wildcard $(CORE)/Inc/*.h) $(wildcard *.h)
	$(CC) $(CFLAGS) -DREPLAY_MAIN $(filter %.c,$(REPLAY_OBJ)) -lm -o $@

t_all: $(OBJ) $(wildcard $(CORE)/Inc/*.h) $(wildcard *.h)
	$(CC) $(CFLAGS) $(OBJ) -lm -o $@

t_link: $(LINK) $(wildcard $(CORE)/Inc/*.h) $(wildcard *.h)
	$(CC) $(CFLAGS) $(LINK) -lm -o $@

clean:
	rm -rf t_all t_all.dSYM t_link t_link.dSYM sim_vehicle sim_vehicle.dSYM replay replay.dSYM

.PHONY: test clean
