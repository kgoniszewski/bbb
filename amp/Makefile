CXX ?= clang++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra -I dsp
LDFLAGS ?= -framework Accelerate

DSP = dsp/amp_engine.cpp dsp/tone_stack.cpp dsp/ir_convolver.cpp dsp/wav_io.cpp dsp/ls_api.cpp dsp/demo_guitar.cpp

.PHONY: all test clean

all: build/test_amp build/render_amp

build:
	mkdir -p build

build/test_amp: $(DSP) tests/test_amp.cpp | build
	$(CXX) $(CXXFLAGS) $(DSP) tests/test_amp.cpp $(LDFLAGS) -o $@

build/render_amp: $(DSP) tools/render_amp.cpp | build
	$(CXX) $(CXXFLAGS) $(DSP) tools/render_amp.cpp $(LDFLAGS) -o $@

test: build/test_amp build/render_amp
	./build/test_amp
	./build/render_amp --out /tmp/leadstack_lead.wav --seconds 3
	./build/render_amp --out /tmp/leadstack_rhythm.wav --seconds 2 --rhythm

clean:
	rm -rf build
