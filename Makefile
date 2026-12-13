# box-packer build system
#
# Common uses:
#   make                 build the packing CLI
#   make cavity-packer   build the packing CLI
#   make test            run the integration suite
#   make clean           remove build objects and generated binaries
#   make STATIC=1        request a fully static libstdc++/libgcc link

CXX ?= g++
JOBS ?= $(shell nproc 2>/dev/null || echo 1)
CXXFLAGS ?= -std=c++20 -O3 -DNDEBUG -pthread
CPPFLAGS += -Isrc
BUILD_DIR ?= .build-tmp
OBJ_DIR := $(BUILD_DIR)/obj
BIN_DIR ?= bin
BIN ?= $(BIN_DIR)/cavity-packer

ifeq ($(STATIC),1)
LDFLAGS += -static
endif

COMMON_SRCS := src/core/json.cpp src/core/geometry_io.cpp src/core/contour_geometry.cpp \
	src/core/geometry_ops.cpp src/input/contact_model.cpp src/input/model.cpp \
	src/solver/state.cpp src/solver/search_types.cpp src/solver/runtime_config.cpp \
	src/solver/serialization.cpp src/solver/contact_fast.cpp src/solver/candidates.cpp \
	src/solver/beam_search.cpp src/solver/result_output.cpp \
	src/solver/standard_search.cpp src/input/cli.cpp
FACE_ENGINE_SRCS := src/face_tiling_model.cpp src/face_tiling_contact.cpp \
	src/face_tiling_placement.cpp src/face_tiling_probe.cpp src/face_tiling_hardest_first.cpp \
	src/face_tiling_hardest_branching.cpp src/face_tiling_hardest_context.cpp
CAVITY_SRCS := src/main.cpp src/app/cli_runner.cpp src/face_tiling.cpp \
	$(FACE_ENGINE_SRCS) \
	src/face/layout_graph_search.cpp src/face/layout_graph_search_internal_lns.cpp \
	src/face/layout_graph_search_helpers_1.cpp src/face/layout_graph_search_helpers_2.cpp \
	src/face/layout_graph_search_helpers_3.cpp src/face/layout_graph_search_helpers_4.cpp src/face/layout_graph_search_entry.cpp \
	$(COMMON_SRCS)

COMMON_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(COMMON_SRCS))
FACE_ENGINE_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(FACE_ENGINE_SRCS))
LAYOUT_GRAPH_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(filter src/face/layout_graph_search%.cpp,$(CAVITY_SRCS)))
CAVITY_OBJS := $(patsubst %.cpp,$(OBJ_DIR)/%.o,$(CAVITY_SRCS))
DEPS := $(CAVITY_OBJS:.o=.d)

CPP_TEST_NAMES := face-cavity-filter face-cavity-production-localization \
	face-cavity-source-prescreen face-contact-events face-localization-cache \
	face-nofit-backend face-nofit-gate-options face-sweep nofit-filter-regression \
	contact-tolerance
CPP_TEST_BINS := $(addprefix $(BUILD_DIR)/cpp-tests/,$(CPP_TEST_NAMES))
CPP_TEST_CXXFLAGS ?= -std=c++20 -O1 -pthread -Isrc -MMD -MP
CPP_TEST_DEPS := $(CPP_TEST_BINS:=.d)

.PHONY: all cavity-packer test test-cpp-build test-cpp clean help

all: cavity-packer

cavity-packer: $(BIN)

$(BIN): $(CAVITY_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

$(OBJ_DIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -MMD -MP -c $< -o $@

-include $(DEPS)
-include $(CPP_TEST_DEPS)

test: $(BIN)
	bash tests/run-all.sh $(BIN)

test-cpp-build: $(CPP_TEST_BINS)

$(BUILD_DIR)/cpp-tests/%: tests/%.cpp tests/face_engine_harness.hpp src/face_tiling.cpp $(FACE_ENGINE_OBJS) $(LAYOUT_GRAPH_OBJS) $(COMMON_OBJS)
	@mkdir -p $(dir $@)
	$(CXX) $(CPP_TEST_CXXFLAGS) $< $(FACE_ENGINE_OBJS) $(LAYOUT_GRAPH_OBJS) $(COMMON_OBJS) $(LDFLAGS) -o $@

test-cpp: $(CPP_TEST_BINS)
	@for test in $(CPP_TEST_BINS); do \
		echo "running $$test"; \
		"$$test" || exit 1; \
	done

clean:
	rm -rf $(OBJ_DIR) $(BUILD_DIR)/cpp-tests
	rm -f $(BIN)

help:
	@printf '%s\n' \
	  'Targets:' \
	  '  all              build the packing CLI' \
	  '  cavity-packer    build the main packing CLI' \
	  '  test             run tests/run-all.sh' \
	  '  test-cpp-build   build the CPU kernel/engine regression tests' \
	  '  test-cpp         build and run the CPU kernel/engine tests' \
	  '  clean            remove build outputs' \
	  '' \
	  'Useful variables: CXX CXXFLAGS CPPFLAGS LDFLAGS JOBS STATIC BIN BUILD_DIR'
