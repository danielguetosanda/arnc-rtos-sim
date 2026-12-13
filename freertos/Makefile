# Build: make          (FreeRTOS downloaded to ~/FreeRTOS)
# Other location: make KERNEL=/path/to/FreeRTOS/Source
KERNEL ?= $(HOME)/FreeRTOS/FreeRTOS/Source
PORT   := $(KERNEL)/portable/ThirdParty/GCC/Posix
INC    := -I. -I../include -I$(KERNEL)/include -I$(PORT) -I$(PORT)/utils
C_SRC  := $(KERNEL)/tasks.c $(KERNEL)/queue.c $(KERNEL)/list.c \
          $(KERNEL)/portable/MemMang/heap_3.c $(PORT)/port.c $(PORT)/utils/wait_for_event.c
CPP_SRC := main_freertos.cpp ../src/hal_audio_sim.cpp ../src/dsp_pipeline.cpp ../src/telemetry_tx.cpp

arnc_freertos: $(CPP_SRC) FreeRTOSConfig.h
	mkdir -p obj
	cd obj && gcc -O2 -pthread -I.. -I$(KERNEL)/include -I$(PORT) -I$(PORT)/utils -c $(C_SRC)
	g++ -std=c++17 -O3 -pthread $(INC) $(CPP_SRC) obj/*.o -o $@

clean:
	rm -rf obj arnc_freertos
