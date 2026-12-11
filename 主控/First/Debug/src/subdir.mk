################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../src/app_hooks.c \
../src/bt_control.c \
../src/hal_warmstart.c \
../src/k230_parser.c \
../src/motor_command.c \
../src/motor_driver.c \
../src/new_thread0_entry.c \
../src/new_thread1_entry.c \
../src/robot_control.c \
../src/sensor_driver.c 

C_DEPS += \
./src/app_hooks.d \
./src/bt_control.d \
./src/hal_warmstart.d \
./src/k230_parser.d \
./src/motor_command.d \
./src/motor_driver.d \
./src/new_thread0_entry.d \
./src/new_thread1_entry.d \
./src/robot_control.d \
./src/sensor_driver.d 

OBJS += \
./src/app_hooks.o \
./src/bt_control.o \
./src/hal_warmstart.o \
./src/k230_parser.o \
./src/motor_command.o \
./src/motor_driver.o \
./src/new_thread0_entry.o \
./src/new_thread1_entry.o \
./src/robot_control.o \
./src/sensor_driver.o 

SREC += \
First.srec 

MAP += \
First.map 


# Each subdirectory must supply rules for building sources it contributes
src/%.o: ../src/%.c
	$(file > $@.in,-mthumb -mfloat-abi=hard -mcpu=cortex-m85+nopacbti -O2 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-strict-aliasing -Wunused -Wuninitialized -Wall -Wextra -Wmissing-declarations -Wconversion -Wpointer-arith -Wshadow -Wlogical-op -Waggregate-return -Wfloat-equal -g -D_RENESAS_RA_ -D_RA_CORE=CPU0 -D_RA_ORDINAL=1 -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/fsp_cfg/bsp" -I"." -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_gen" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/fsp_cfg" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra_cfg/aws" -I"F:/MYWORK/program/RS/SEC/workspace/First/src" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc/api" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/inc/instances" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/fsp/src/rm_freertos_port" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/aws/FreeRTOS/FreeRTOS/Source/include" -I"F:/MYWORK/program/RS/SEC/workspace/First/ra/arm/CMSIS_6/CMSIS/Core/Include" -std=c99 -Wno-stringop-overflow -Wno-format-truncation -flax-vector-conversions --param=min-pagesize=0 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" -c -o "$@" -x c "$<")
	@echo Building file: $< && arm-none-eabi-gcc @"$@.in"

