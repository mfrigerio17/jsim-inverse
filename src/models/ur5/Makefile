dir_gen := ./robcogen-erated
model := ur5.kindsl

test_scripts := $(dir_gen)/testall.m $(dir_gen)/testall.sh

all : $(dir_gen)/cpp $(dir_gen)/octave $(test_scripts)

$(dir_gen)/cpp : $(model)
	rcg --cpp --output $@ $<

$(dir_gen)/octave : $(model)
	rcg --octave --output $@ $<

$(test_scripts) : $(model)
	rcg --tests --output $(dir_gen) $<
