# Makefile for assignment2_rt

# Workspace root (relative to RT_Assignment2)
WS_DIR = ../..

# Package name
PKG_NAME = assignment2_rt

.PHONY: all build clean run

all: build

build:
	@echo "Building package $(PKG_NAME) and dependencies..."
	cd $(WS_DIR) && colcon build --symlink-install

clean:
	@echo "Cleaning package $(PKG_NAME)..."
	rm -rf $(WS_DIR)/build/$(PKG_NAME)
	rm -rf $(WS_DIR)/install/$(PKG_NAME)
	@echo "Clean complete."

# ROS2 Setup (Adjust if needed, detected: jazzy)
ROS_DISTRO_SETUP = /opt/ros/jazzy/setup.bash

run:
	@echo "Launching system..."
	bash -c "source $(ROS_DISTRO_SETUP); source $(WS_DIR)/install/setup.bash; ros2 launch $(PKG_NAME) assignment2.launch.py"

# Helper to source the setup file
setup:
	@echo "Run this in your shell: source $(WS_DIR)/install/setup.bash"
