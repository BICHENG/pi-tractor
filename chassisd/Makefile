CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -pthread
PREFIX ?= /usr/local

SOURCES := main.cpp config.cpp chassisd.cpp
TARGET := chassisd

all: $(TARGET)

$(TARGET): $(SOURCES) config.h chassisd.h
	$(CXX) $(CXXFLAGS) $(SOURCES) -o $@

install: $(TARGET)
	install -m 0755 $(TARGET) $(PREFIX)/bin/$(TARGET)

clean:
	rm -f $(TARGET)
