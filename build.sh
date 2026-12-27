#!/bin/bash
sudo rm target targetless test/closed_loop_task CMakeCache.txt Makefile
sudo rm /tmp/graph*
cmake .
make
sudo make install
