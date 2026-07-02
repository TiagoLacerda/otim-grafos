SOURCE := $(wildcard *.cpp */*.cpp */*/*.cpp)

FLAGS := -Wall -O3 -Wno-unused-variable -fopenmp

INCLUDES := -Iinclude -IC:/raylib/raylib/src

LIBS := -LC:/raylib/raylib/src -lraylib -lopengl32 -lgdi32 -lwinmm

build:
	g++ \
	src/a_star/a_star.cpp \
	src/cell/cell.cpp \
	src/grid/grid_io.cpp \
	src/grid/grid_utils.cpp \
	src/utils/utils.cpp \
	src/main.cpp \
	-o main.exe $(FLAGS) $(INCLUDES) $(LIBS)

tests:
	g++ \
	src/test.cpp \
	src/a_star/a_star.cpp \
	src/a_star/a_star.test.cpp \
	src/cell/cell.cpp \
	src/grid/grid_io.cpp \
	src/grid/grid_utils.cpp \
	src/grid/grid.test.cpp \
	src/grid/grid_io.test.cpp \
	src/grid/grid_utils.test.cpp \
	-o tests.exe $(FLAGS) $(INCLUDES) $(LIBS)

benchmark_mapper:
	g++ \
	src/benchmark_mapper.cpp \
	src/a_star/a_star.cpp \
	src/cell/cell.cpp \
	src/grid/grid_io.cpp \
	src/grid/grid_utils.cpp \
	src/utils/utils.cpp \
	-o benchmark_mapper.exe $(FLAGS) $(INCLUDES) $(LIBS)

benchmark-mapper: benchmark_mapper

benchmark_runner:
	g++ \
	src/benchmark_runner.cpp \
	src/a_star/a_star.cpp \
	src/cell/cell.cpp \
	src/grid/grid_io.cpp \
	src/grid/grid_utils.cpp \
	-o benchmark_runner.exe $(FLAGS) $(INCLUDES) $(LIBS)

benchmark-runner: benchmark_runner

benchmark_reader:
	g++ \
	src/benchmark_reader.cpp \
	-o benchmark_reader.exe $(FLAGS) $(INCLUDES) $(LIBS)

benchmark-reader: benchmark_reader
