.PHONY: drivers inventory components mock demo source
drivers:
	python3 -B tools/driver_matrix.py --check
	sh tests/meta-check.sh
	UDI_VARIANTS=1 sh tests/freestanding.sh x86_64 i686

inventory:
	python3 -B tools/driver_matrix.py

components:
	sh tests/components.sh

mock:
	sh tests/linux-vfio/run-mock.sh

demo:
	python3 -I tools/export_source.py demo

source:
	python3 -B tools/driver_matrix.py --check
	python3 -I tools/export_source.py full
