CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -pedantic
INCLUDES  = -Iinclude -IPhase1

CORE   = Phase1/graph.cpp Phase1/queries.cpp
P2SRC  = Phase2/kpaths.cpp Phase2/approx.cpp
P3SRC  = Phase3/scheduler.cpp

.PHONY: all clean debug

all: phase1 phase2 phase3

phase1: $(CORE) Phase1/main.cpp Phase1/*.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) $(CORE) Phase1/main.cpp -o $@

phase2: $(CORE) $(P2SRC) Phase2/main.cpp Phase1/*.hpp Phase2/*.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -IPhase2 $(CORE) $(P2SRC) Phase2/main.cpp -o $@

phase3: $(CORE) $(P3SRC) Phase3/main.cpp Phase1/*.hpp Phase3/*.hpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) -IPhase3 $(CORE) $(P3SRC) Phase3/main.cpp -o $@

# Unoptimised build with sanitizers, for chasing bugs.
debug: CXXFLAGS = -std=c++17 -O0 -g -Wall -Wextra -fsanitize=address,undefined
debug: clean all

clean:
	rm -f phase1 phase2 phase3
