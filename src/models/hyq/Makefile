dir_gen := ./robcogen-erated
model := hyq.kindsl

test_scripts := $(dir_gen)/testall.m $(dir_gen)/testall.sh

all : $(dir_gen)/cpp $(dir_gen)/octave $(test_scripts)

$(dir_gen)/cpp : $(model)
	rcg --floating --cpp --output $@ $<

$(dir_gen)/octave : $(model)
	rcg --floating --octave --output $@ $<

$(test_scripts) : $(model)
	rcg --floating --tests --output $(dir_gen) $<
