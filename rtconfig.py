import os

# toolchains options
ARCH = 'arm'
CPU = 'cortex-m4'
CROSS_TOOL = 'gcc'

# cross_tool provides the cross compiler
# EXEC_PATH is the compiler execute path, for example, CodeSourcery, Keil MDK, IAR
PLATFORM = 'gcc'
EXEC_PATH = ''

if os.getenv('RTT_EXEC_PATH'):
    EXEC_PATH = os.getenv('RTT_EXEC_PATH')

PREFIX = 'arm-none-eabi-'
CC = PREFIX + 'gcc'
AS = PREFIX + 'gcc'
AR = PREFIX + 'ar'
CXX = PREFIX + 'g++'
LINK = PREFIX + 'gcc'
TARGET_EXT = 'elf'
SIZE = PREFIX + 'size'
OBJDUMP = PREFIX + 'objdump'
OBJCPY = PREFIX + 'objcopy'
DEVICE = ' -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16'
CFLAGS = DEVICE + ' -std=gnu99 -ffunction-sections -fdata-sections -Wall -g -gdwarf-2'
AFLAGS = DEVICE + ' -c -x assembler-with-cpp'
LFLAGS = DEVICE + ' -T linkscripts//STM32G474VETx//link.lds -Wl,--gc-sections,-Map=rt-thread.map,--cref'
CPATH = ''
LPATH = ''
CXXFLAGS = DEVICE + ' -std=gnu++11 -ffunction-sections -fdata-sections -Wall -g -gdwarf-2'
POST_ACTION = OBJCPY + ' -O binary $TARGET rtthread.bin\n' + SIZE + ' $TARGET'
