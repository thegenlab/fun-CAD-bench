"""FunCADBench: the 46 mechanism-design tasks and the program that evaluates a design and a binding.

    python -m funcadbench tasks
    python -m funcadbench eval --task 25 --design DIR --binding DIR -o OUT
    python -m funcadbench evaluate SUBMISSION -o OUT

This package uses the evaluation core (simulation, geometry audit, verdict) and no agent, model or
agent-loop code. FunCAD-Harness is one way to produce a design and a binding; it is not needed here.
"""
BENCHMARK, VERSION = "FunCADBench", "1.0"
