CFLAGS ?= -O2 -g -Wall -Wextra
CFLAGS += -fPIC -fvisibility=hidden -pthread

libj2534_mdi.so: mdi.c j2534.h
	$(CC) $(CFLAGS) -shared -o $@ mdi.c

test: libj2534_mdi.so
	python3 test_fake.py

install: libj2534_mdi.so
	mkdir -p ~/.passthru
	install -m755 libj2534_mdi.so ~/.passthru/
	install -m644 mdi.json ~/.passthru/

clean:
	rm -f libj2534_mdi.so

.PHONY: test install clean
