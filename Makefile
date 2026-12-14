SHELL := /bin/bash
ROS_DISTRO ?= $(shell ls /opt/ros 2>/dev/null | head -n1)
ROS_SETUP := /opt/ros/$(ROS_DISTRO)/setup.bash
WS_SETUP := $(CURDIR)/install/setup.bash

PKGS ?=
COLCON_FLAGS ?= --symlink-install
BUILD_TYPE ?=

.DEFAULT_GOAL := help
.PHONY: help build test list clean

help:
	@echo "Targets:"
	@echo "  make build                    build semua package"
	@echo "  make build PKGS=\"a b\"         build package tertentu"
	@echo "  make test                     jalankan test"
	@echo "  make list                     daftar package di workspace"
	@echo "  make clean                    hapus build/ install/ log/"
	@echo ""
	@echo "Variabel:"
	@echo "  PKGS        package yang dipilih (default: semua)"
	@echo "  BUILD_TYPE  Debug / Release / RelWithDebInfo (default: kosong)"
	@echo ""
	@echo "Contoh:"
	@echo "  make build PKGS=my_action_pkg"
	@echo "  make build BUILD_TYPE=Release"
	@echo ""
	@echo "ROS_DISTRO=$(ROS_DISTRO)"

build:
	@source $(ROS_SETUP) && \
	colcon build $(COLCON_FLAGS) \
	  $(if $(BUILD_TYPE),--cmake-args -DCMAKE_BUILD_TYPE=$(BUILD_TYPE),) \
	  $(if $(PKGS),--packages-select $(PKGS),)
	@echo ""
	@echo "Build selesai. Jalankan: source install/setup.bash"

test:
	@source $(ROS_SETUP) && source $(WS_SETUP) && \
	colcon test $(if $(PKGS),--packages-select $(PKGS),) && \
	colcon test-result --verbose

list:
	@source $(ROS_SETUP) && colcon list

clean:
	rm -rf build install log
	@echo "build/, install/, dan log/ sudah dihapus."
