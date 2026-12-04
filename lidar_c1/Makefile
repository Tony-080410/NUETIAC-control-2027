# Linux / ARM 单板机（树莓派 / 香橙派 / Jetson / RDK）一键编译 Makefile
CXX      ?= g++
CXXFLAGS ?= -std=c++11 -O2 -Wall -Wextra

SDK_DIR  := rplidar_sdk
SDK_INC  := -I$(SDK_DIR)/sdk/include -Isrc
SDK_LIB  := $(SDK_DIR)/output/Linux/Release/libsl_lidar_sdk.a
LDFLAGS  := -lpthread -lrt -lm

BUILD_DIR := build

.PHONY: all sdk clean test

all: $(BUILD_DIR)/test_cluster_sim $(BUILD_DIR)/main_demo

sdk: $(SDK_LIB)

$(SDK_LIB):
	$(MAKE) -C $(SDK_DIR)/sdk

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/lidar_c1_front_cluster.o: src/lidar_c1_front_cluster.cpp src/lidar_c1_front_cluster.h | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(SDK_INC) -c src/lidar_c1_front_cluster.cpp -o $@

$(BUILD_DIR)/main_demo: examples/main_demo.cpp $(BUILD_DIR)/lidar_c1_front_cluster.o $(SDK_LIB)
	$(CXX) $(CXXFLAGS) $(SDK_INC) examples/main_demo.cpp $(BUILD_DIR)/lidar_c1_front_cluster.o $(SDK_LIB) $(LDFLAGS) -o $@

$(BUILD_DIR)/test_cluster_sim: examples/test_cluster_sim.cpp $(BUILD_DIR)/lidar_c1_front_cluster.o $(SDK_LIB)
	$(CXX) $(CXXFLAGS) $(SDK_INC) examples/test_cluster_sim.cpp $(BUILD_DIR)/lidar_c1_front_cluster.o $(SDK_LIB) $(LDFLAGS) -o $@

test: $(BUILD_DIR)/test_cluster_sim
	./$(BUILD_DIR)/test_cluster_sim

clean:
	rm -rf $(BUILD_DIR)
