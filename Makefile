SHELL := /bin/bash

.PHONY: run

ROM ?=

run:
	source /home/airliu/python-venv/bin/activate && python main.py $(if $(ROM),--rom "$(ROM)",)