################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/startup.c \
../ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/system.c 

C_DEPS += \
./ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/startup.d \
./ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/system.d 

OBJS += \
./ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/startup.o \
./ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/system.o 

SREC += \
First.srec 

MAP += \
First.map 


# Each subdirectory must supply rules for building sources it contributes
ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/%.o: ../ra/fsp/src/bsp/cmsis/Device/RENESAS/Source/%.c
	$(file > $@.in,-mthumb -mfloat-abi=hard -mcpu=cortex-m85+nopacbti -O2 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-strict-aliasing -Wunused -Wuninitialized -Wall -Wextra -Wmissing-declarations -Wconversion -Wpointer-arith -Wshadow -Wlogical-op -Waggregate-return -Wfloat-equal -g -D_RENESAS_RA_ -D_RA_CORE=CPU0 -D_RA_ORDINAL=1 -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/fsp_cfg/bsp" -I"." -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_gen" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/fsp_cfg" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/aws" -I"F:/MYWORK/program/RS/SEC/workspace/First/src" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc/api" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc/instances" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/src/rm_freertos_port" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/aws/FreeRTOS/FreeRTOS/Source/include" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/arm/CMSIS_6/CMSIS/Core/Include" -std=c99 -Wno-stringop-overflow -Wno-format-truncation -flax-vector-conversions --param=min-pagesize=0 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -c -o "$@" -x c "$<")
	@echo Building file: $< && arm-none-eabi-gcc @"$@.in"

