CC      := clang-18
CFLAGS  := --target=wasm32 -std=c17 -O2 -Wall -Wextra -ffreestanding -nostdlib \
           -msimd128 -mbulk-memory -mnontrapping-fptoint
LDFLAGS := -fuse-ld=/usr/bin/wasm-ld-18 -Wl,--no-entry \
           -Wl,--stack-first -Wl,--export-table -Wl,--max-memory=1073741824
OUT     := web/main.wasm
PORT    ?= 8000

$(OUT): $(wildcard src/*.c) $(wildcard src/*.h) Makefile
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(filter %.c,$^)

# three.js, copied from npm so that the page can load it without a build step.
THREE   := web/vendor/three.module.js
$(THREE): package-lock.json
	npm ci
	mkdir -p web/vendor
	cp node_modules/three/build/three.core.js \
	   node_modules/three/examples/jsm/controls/OrbitControls.js web/vendor/
	cp node_modules/three/build/three.module.js $@

# The recording that web/viewer.html shows: a cloth on a body. Takes a few minutes.
# OFF=impact-zones,... turns off newer techniques (see tools/common.mjs); add -B to
# record again a recording that is already there.
DEMO    := web/recordings/body.json
BODY    ?= models/robot.glb
OFF_ARG := $(if $(OFF),--off=$(OFF))
SOURCES := $(OUT) tools/common.mjs $(wildcard web/*.js)
$(DEMO): $(BODY) tools/record-body.mjs $(SOURCES) | $(THREE)
	node tools/record-body.mjs $(OFF_ARG) $(BODY) $@
# The same, with the cloth held by two corners: make web/recordings/body-pinned.json
web/recordings/body-pinned.json: $(BODY) tools/record-body.mjs $(SOURCES) | $(THREE)
	node tools/record-body.mjs --pin $(OFF_ARG) $(BODY) $@
# A faster one: make web/recordings/sphere.json
web/recordings/sphere.json: tools/record-sphere.mjs test/shapes.mjs $(SOURCES)
	node tools/record-sphere.mjs $(OFF_ARG) $@

# Keep no half-written recording if a script fails.
.DELETE_ON_ERROR:
.PHONY: test wat serve clean
test: $(OUT) $(THREE)
	node test/test.mjs
	node test/sim.mjs
	node test/mesh-collider.mjs
	node test/body.mjs
	node test/recording.mjs
wat: $(OUT)
	wasm2wat $(OUT)
serve: $(OUT) $(THREE) $(DEMO)
	@echo "Open http://127.0.0.1:$(PORT)/viewer.html"
	python3 -m http.server $(PORT) --bind 127.0.0.1 --directory web
clean:
	rm -rf $(OUT) web/vendor web/recordings
