CXX ?= g++
CXXFLAGS ?= -O3 -std=c++20 -ffp-contract=off -fno-math-errno
LIBS = -pthread -ldl
HEADERS = $(wildcard src/*.hpp) src/glyphs.inc src/contact.h src/kernel.inc
.PHONY: all test windows
all: build/SimBox
build:
	mkdir -p build
build/SimBox: src/main.cpp $(HEADERS) tests/smoke.hpp tests/studio_smoke.hpp | build
	$(CXX) $(CXXFLAGS) $< $(LIBS) -l:libSDL2-2.0.so.0 -o $@
build/physics: tests/physics.cpp $(HEADERS) | build
	$(CXX) $(CXXFLAGS) $< $(LIBS) -o $@
test: build/SimBox build/physics
	cd build && ./physics && SDL_VIDEODRIVER=offscreen ./SimBox --smoke-test
windows: | build
	python3 tools/cross.py build/SimBox.exe
