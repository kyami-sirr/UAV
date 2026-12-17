CXX      ?= g++
BASE      = -std=c++17 -O2 -Wall -Wextra -Werror -I../quadnav -I.
CORE      = $(wildcard ../quadnav/fc_*.cpp)
HDRS      = $(wildcard ../quadnav/fc_*.h *.h sim/*.h)
SRCS      = $(CORE) $(wildcard test_*.cpp)
SIM_SRCS  = $(CORE) $(wildcard sim/*.cpp)

all: run_tests run_scenarios
	./run_tests
	./run_scenarios

# Unit tests: sanitized.
run_tests: $(SRCS) $(HDRS) ../README.md
	$(CXX) $(BASE) -DREADME_PATH='"$(CURDIR)/../README.md"' -fsanitize=address,undefined $(SRCS) -o $@

# Closed-loop scenarios: no sanitizers, -O2 (minutes of simulated flight).
run_scenarios: $(SIM_SRCS) $(HDRS)
	$(CXX) $(BASE) -DOUT_DIR='"$(CURDIR)/out"' $(SIM_SRCS) -o $@

scenarios: run_scenarios
	./run_scenarios

clean:
	rm -rf run_tests run_scenarios out

.PHONY: all scenarios clean
