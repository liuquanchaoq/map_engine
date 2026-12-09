CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -g -Wall -Wextra -Iinclude -MMD -MP
BUILD ?= build

CORE_SRCS := src/tile.cpp src/pyramid.cpp src/updater.cpp src/scheduler.cpp src/targets.cpp
SIM_SRCS := src/sim_world.cpp src/sim_sensors.cpp src/sim_prior.cpp src/clf_loader.cpp
CORE_OBJS := $(patsubst src/%.cpp,$(BUILD)/%.o,$(CORE_SRCS))
SIM_OBJS := $(patsubst src/%.cpp,$(BUILD)/%.o,$(SIM_SRCS))
CORE_LIB := $(BUILD)/libmap_core.a
SIM_LIB := $(BUILD)/libmap_sim.a
DEPS := $(CORE_OBJS:.o=.d) $(SIM_OBJS:.o=.d) \
        $(BUILD)/replay_demo.d $(BUILD)/test_map_core.d \
        $(BUILD)/sim_demo.d $(BUILD)/sim_viewer.d $(BUILD)/ply_map.d

QT_CFLAGS := $(shell pkg-config --cflags Qt5Widgets Qt5Gui Qt5Core)
QT_LIBS := $(shell pkg-config --libs Qt5Widgets Qt5Gui Qt5Core)

-include $(DEPS)

.PHONY: all test run run-sim viewer run-viewer run-ply clean

all: $(BUILD)/replay_demo $(BUILD)/test_map_core $(BUILD)/sim_demo $(BUILD)/sim_viewer $(BUILD)/ply_map

$(BUILD):
	mkdir -p $(BUILD)

$(BUILD)/%.o: src/%.cpp | $(BUILD)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(CORE_LIB): $(CORE_OBJS)
	ar rcs $@ $^

$(SIM_LIB): $(SIM_OBJS)
	ar rcs $@ $^

$(BUILD)/replay_demo: tools/replay_demo.cpp $(CORE_LIB) | $(BUILD)
	$(CXX) $(CXXFLAGS) tools/replay_demo.cpp -L$(BUILD) -lmap_core -o $@

$(BUILD)/test_map_core: tests/test_map_core.cpp $(CORE_LIB) | $(BUILD)
	$(CXX) $(CXXFLAGS) tests/test_map_core.cpp -L$(BUILD) -lmap_core -o $@

$(BUILD)/sim_demo: tools/sim_demo.cpp $(SIM_LIB) $(CORE_LIB) | $(BUILD)
	$(CXX) $(CXXFLAGS) tools/sim_demo.cpp -L$(BUILD) -lmap_sim -lmap_core -o $@

$(BUILD)/sim_viewer: tools/sim_viewer.cpp $(SIM_LIB) $(CORE_LIB) | $(BUILD)
	$(CXX) $(CXXFLAGS) $(QT_CFLAGS) -fPIC tools/sim_viewer.cpp \
		-L$(BUILD) -lmap_sim -lmap_core $(QT_LIBS) -o $@

$(BUILD)/ply_map: tools/ply_map.cpp $(CORE_LIB) | $(BUILD)
	$(CXX) $(CXXFLAGS) tools/ply_map.cpp -L$(BUILD) -lmap_core -lz -o $@

test: $(BUILD)/test_map_core
	./$(BUILD)/test_map_core

run: $(BUILD)/replay_demo
	./$(BUILD)/replay_demo

run-sim: $(BUILD)/sim_demo
	./$(BUILD)/sim_demo

viewer: $(BUILD)/sim_viewer

run-viewer: $(BUILD)/sim_viewer
	./$(BUILD)/sim_viewer

run-ply: $(BUILD)/ply_map
	./$(BUILD)/ply_map data/rosbag2_2024_09_10-11_00_12.ply

clean:
	rm -rf $(BUILD)
