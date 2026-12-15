SHELL := /bin/bash
ROS_DISTRO ?= $(shell ls /opt/ros 2>/dev/null | head -n1)
ROS_SETUP := /opt/ros/$(ROS_DISTRO)/setup.bash
WS_SETUP := $(CURDIR)/install/setup.bash

PKGS ?=
COLCON_FLAGS ?= --symlink-install
BUILD_TYPE ?=

PKG ?= my_gazebo_pkg
LAUNCH ?= sim.launch.py
ARGS ?=
MAP ?= playground

.DEFAULT_GOAL := help
.PHONY: help build test list clean run teleop reset slam save-map

help:
	@echo "Targets:"
	@echo "  make build                    build semua package"
	@echo "  make build PKGS=\"a b\"         build package tertentu"
	@echo "  make test                     jalankan test"
	@echo "  make list                     daftar package di workspace"
	@echo "  make run                      jalankan demo (default: Gazebo sim)"
	@echo "  make teleop                   keyboard teleop (via /cmd_vel_raw + safety guard)"
	@echo "  make reset                    respawn robot (sim harus jalan)"
	@echo "  make slam                     Gazebo + SLAM (slam_toolbox) + RViz"
	@echo "  make save-map                 simpan peta ke src/my_slam_pkg/maps/"
	@echo "  make clean                    hapus build/ install/ log/"
	@echo ""
	@echo "Variabel:"
	@echo "  PKGS        package yang dipilih (default: semua)"
	@echo "  BUILD_TYPE  Debug / Release / RelWithDebInfo (default: kosong)"
	@echo "  PKG         package untuk 'make run' (default: my_gazebo_pkg)"
	@echo "  LAUNCH      launch file untuk 'make run' (default: sim.launch.py)"
	@echo "  ARGS        argumen launch, mis. ARGS=\"use_rviz:=false\""
	@echo "  MAP         nama peta untuk 'make save-map' (default: playground)"
	@echo ""
	@echo "Contoh:"
	@echo "  make build PKGS=my_action_pkg"
	@echo "  make build BUILD_TYPE=Release"
	@echo "  make run"
	@echo "  make run PKG=my_lidar_pkg LAUNCH=lidar_demo.launch.py"
	@echo "  make run ARGS=\"v_samples:=1\""
	@echo "  make slam"
	@echo "  make save-map MAP=lab_room"
	@echo ""
	@echo "ROS_DISTRO=$(ROS_DISTRO)"

build:
	@source $(ROS_SETUP) && \
	colcon build $(COLCON_FLAGS) \
	  $(if $(BUILD_TYPE),--cmake-args -DCMAKE_BUILD_TYPE=$(BUILD_TYPE),) \
	  $(if $(PKGS),--packages-select $(PKGS),)
	@echo ""
	@echo "Build selesai. Jalankan: source install/setup.bash"

run:
	@test -f $(WS_SETUP) || { echo "install/setup.bash belum ada. Jalankan 'make build' dulu."; exit 1; }
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	ros2 launch $(PKG) $(LAUNCH) $(ARGS)

teleop:
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_raw

slam:
	@test -f $(WS_SETUP) || { echo "install/setup.bash belum ada. Jalankan 'make build' dulu."; exit 1; }
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	ros2 launch my_slam_pkg slam.launch.py $(ARGS)

save-map:
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	cd $(CURDIR)/src/my_slam_pkg && \
	ros2 run nav2_map_server map_saver_cli -f maps/$(MAP) -t /map

reset:
	@test -f $(WS_SETUP) || { echo "install/setup.bash belum ada. Jalankan 'make build' dulu."; exit 1; }
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	timeout 6 ros2 service call /reset_robot std_srvs/srv/Trigger "{}" || { \
	  echo "Simulasi belum jalan. Jalankan 'make run' dulu, lalu tekan 'r' di jendela Gazebo."; exit 1; }


test:
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	colcon test $(if $(PKGS),--packages-select $(PKGS),) && \
	colcon test-result --verbose

list:
	@source $(ROS_SETUP) && colcon list

clean:
	rm -rf build install log
	@echo "build/, install/, dan log/ sudah dihapus."
