.PHONY: all flash clean

all:
	cmake --build --preset Debug

flash:
	cmake --build --preset Debug
	STM32_Programmer_CLI -c port=SWD mode=UR reset=HWrst freq=100 -w "build/Debug/AcousticChair.elf" -v -rst

clean:
	cmake --build --preset Debug --target clean