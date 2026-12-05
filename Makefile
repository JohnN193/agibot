.PHONY: module test lint kinematics clean

module:
	./build.sh

test:
	PYTHONPATH=src python3 -m pytest -q tests

lint:
	ruff check src tests tools
	ruff format --check src tests tools

SRC_URDF := third_party/genie_sim/G2_NO_GRIPPER.urdf
KIN := src/agibot_g2/urdf

kinematics:
	python3 tools/extract_chain.py $(SRC_URDF) arm_base_link arm_l_end_link g2_left_arm $(KIN)/g2_left_arm.urdf
	python3 tools/extract_chain.py $(SRC_URDF) arm_base_link arm_r_end_link g2_right_arm $(KIN)/g2_right_arm.urdf
	python3 tools/extract_chain.py $(SRC_URDF) base_link arm_base_link g2_body $(KIN)/g2_body.urdf
	python3 tools/extract_chain.py $(SRC_URDF) head_base_link head_link3 g2_head $(KIN)/g2_head.urdf

clean:
	rm -rf dist venv
