# Automatically detect STM32CubeCLT installation
STM32_CLT ?= $(lastword $(sort $(wildcard /opt/ST/STM32CubeCLT_*)))

# Configure local toolchain environment
ifneq ($(STM32_CLT),)
export PATH := $(STM32_CLT)/GNU-tools-for-STM32/bin:$(STM32_CLT)/Ninja/bin:$(STM32_CLT)/STM32CubeProgrammer/bin:$(PATH)
endif

.PHONY: all configure flash clean rebuild

all:
	cmake --build --preset Debug

configure:
	cmake --preset Debug --fresh

flash: all
	STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst freq=100 -w "build/Debug/AcousticChair.elf" -v -rst

clean:
	cmake --build --preset Debug --target clean