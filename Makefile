PYTHON ?= python3

SPEC_FILES := \
	spec/front.md \
	spec/sections/a-system.md \
	spec/sections/b-analog-and-clocking.md \
	spec/sections/c-fpga-dsp-and-routing.md \
	spec/sections/d-network-control-and-stacking.md \
	spec/sections/e-verification-and-standards.md

.PHONY: check export pdf clean

check:
	$(PYTHON) tools/check_params.py
	$(PYTHON) -m unittest tools/test_ci_plan.py

export:
	$(PYTHON) tools/export_json.py

pdf:
	mkdir -p build
	pandoc $(SPEC_FILES) \
	  --from=gfm \
	  --toc \
	  --pdf-engine=weasyprint \
	  -o build/diy-aes67-mixer-spec.pdf

clean:
	rm -rf build
