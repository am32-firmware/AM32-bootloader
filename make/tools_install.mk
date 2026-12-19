# rules to download and install the tools for windows and linux

# download location for tools
WINDOWS_TOOLS=https://firmware.ardupilot.org/Tools/AM32-tools/windows-tools.zip
LINUX_TOOLS=https://firmware.ardupilot.org/Tools/AM32-tools/linux-tools.tar.gz
MACOS_TOOLS=https://firmware.ardupilot.org/Tools/AM32-tools/macos-tools.tar.gz

ifeq ($(OS),Windows_NT)

# MSYS2's tar is GNU tar, which cannot read ZIP files
ifeq ($(MSYSTEM),UCRT64)
UNZIP_TOOLS:=unzip -oq
else
# tar.exe fails on two non-ASCII names in the zip, so check for the compiler instead of its status
UNZIP_TOOLS:=-"$(SystemRoot)\System32\tar.exe" -xf
WIN_GCC:=tools\windows\xpack-arm-none-eabi-gcc-10.3.1-2.3\bin\arm-none-eabi-gcc.exe
endif

arm_sdk_install:
	@echo Installing windows tools
	@echo downloading windows-tools.zip
	@powershell -Command "& { (New-Object System.Net.WebClient).DownloadFile('$(WINDOWS_TOOLS)', 'windows-tools.zip') }"
	@echo unpacking windows-tools.zip
ifneq ($(MSYSTEM),UCRT64)
	@if exist "$(WIN_GCC)" del "$(WIN_GCC)"
endif
	@$(UNZIP_TOOLS) windows-tools.zip
ifneq ($(MSYSTEM),UCRT64)
	@if not exist "$(WIN_GCC)" (echo Failed to unpack windows-tools.zip & exit /B 1)
endif
	@echo windows tools install done

else
# MacOS and Linux
UNAME_S := $(shell uname -s)

ifeq ($(UNAME_S),Darwin)

arm_sdk_install:
	@echo Installing macos tools
	@wget $(MACOS_TOOLS)
	@tar xzf macos-tools.tar.gz
	@echo macos tools install done

else

arm_sdk_install:
	@echo Installing linux tools
	@wget $(LINUX_TOOLS)
	@tar xzf linux-tools.tar.gz
	@echo linux tools install done

endif
endif
