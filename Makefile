ROLE ?= tag

.PHONY: image rebuild-image build flash build-flash shell clean

image:
	./build.sh image

rebuild-image:
	./build.sh rebuild-image

build:
	./build.sh build $(ROLE)

flash:
	./build.sh flash $(ROLE)

build-flash: build flash

shell:
	./build.sh shell

clean:
	./build.sh clean
