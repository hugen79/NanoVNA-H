NanoVNA - Very tiny handheld Vector Network Analyzer
==========================================================
DIY的矢量网络分析仪，原项目地址[https://github.com/ttrftech/NanoVNA](https://github.com/ttrftech/NanoVNA),修改了部分电路，增加了电池管理电路，重新设计了PCB。改进了的频率算法，可以利用si5351的奇次谐波扩展支持到900MHz的测量频率，设计了金属屏蔽片，可以减少外部干扰提高测量精度，si5351直接输出的50K-300MHz频段提供优于70dB的动态。最新版本的rev3.5版本硬件可以扩展到1.5GHz以上，更多信息请参考[NanoVNA.com](https://nanovna.com/)。

We remade NanoVNA based on edy555 (https://github.com/ttrftech/NanoVNA) , but  modified some circuits, added battery management circuits, and redesigned the PCB. The improved frequency algorithm can use the odd harmonic extension of si5351 to support the measurement frequency up to 900MHz. The metal shield is designed to reduce the external interference and improve the measurement accuracy. The 50k-300MHz frequency range of the si5351 direct output provides better than 70dB dynamic. The latest version of rev3.5 hardware can be extended to above 1.5GHz. For more information, please refer to [NanoVNA.com](https://nanovna.com/) .



![](doc/NanoVNA-H-2.jpg)


## 编译
## Build firmware
NanoVNA-H   `TARGET = F072`

NanoVNA-H4 `TARGET = F303`



Both targets were built with Arm GNU Toolchain 15.2.Rel1 (GCC 15.2.1). The bilingual F072 build uses `-Os` with `-O2` for DSP, synthesizer and math. H4 keeps its original mixed optimization settings.

1.2.52 includes English and Simplified Chinese menus. Select **CONFIG → 中文 / EN** to switch immediately, then **保存设置** to persist the current configuration. Select **设置 → English** to switch back. Expert Settings and Measure submenus, technical readouts and the shell stay in English. Use `BILINGUAL=no` in a separate `BUILDDIR` for an English-only build.

### Clock generator variants

Each board can be built for its clock generator chip with `CLOCK=SI`, `CLOCK=MS`, or `CLOCK=ZK`:

- `SI` selects Si5351, the H4_SI5351 band table, and the 290.00011 MHz harmonic threshold.
- `MS` selects MS5351, the 36H_MS5351 band table, and the 290.00011 MHz harmonic threshold.
- `ZK` selects ZeeTK/SJWCH5351, the 37H_SJWCH5351 band table, and the 300.00011 MHz harmonic threshold.

`ZK` remains the default when `CLOCK` is not specified. Build each variant in its own `BUILDDIR`, for example:

```
$ make TARGET=F072 CLOCK=SI BUILDDIR=build-h-si
$ make TARGET=F303 CLOCK=MS BUILDDIR=build-h4-ms
```

### SD card notes

NanoVNA-H supports FAT12/FAT16/FAT32 with 8.3 names only. NanoVNA-H4 also supports exFAT and long names up to 64 characters (CP866-compatible names; the browser truncates long names on screen). The H4 default SD SPI clock is 36 MHz; use `SD_SLOW=yes` in a separate `BUILDDIR` to build an 18 MHz compatibility variant.

`sd_read FILE` returns a four-byte little-endian file size followed by the data; a read error pads the advertised length with zeros and prints `err: read`. On H4, legacy `sd_read` rejects exFAT files larger than 4,294,967,295 bytes with `err: size`; use checked mode for those files. `sd_read FILE checked` instead returns a sequence of two-byte little-endian block lengths (1 to 512) followed by the block data. A zero length terminates success; `0xffff` terminates failure and all earlier blocks must be discarded.

The checked-in menu glyphs are a WenQuanYi bitmap subset. With Debian `xfonts-wqy` and Python `freetype-py`, run `python3 tools/menu_font.py` to regenerate them. See `fonts/WQY-COPYRIGHT` and `fonts/WQY-GPL-2` for licensing.

This repository bundles the required ChibiOS tree in `ChibiOS.7z`. The pinned `ChibiOS` git submodule is incompatible with `NANOVNA_STM32_F072/mcuconf.h` and fails to compile; it is not used by default—extract `ChibiOS.7z` instead of initializing the submodule:

```
$ 7z x ChibiOS.7z
```

If `7z` is unavailable, `python3 -m py7zr x ChibiOS.7z` works as a fallback. If you keep the extracted `ChibiOS` directory elsewhere (or want out-of-tree build artifacts), pass `CHIBIOS=/path/to/ChibiOS` and `BUILDDIR=/path/to/build` to `make`.



### MacOSX

Install cross tools and firmware updating tool.

```
$ brew tap px4/px4
$ brew install gcc-arm-none-eabi-80
$ brew install dfu-util

```

### Linux

Download arm cross tools from [here](https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain/gnu-rm/downloads).
Use `arm-none-eabi-gcc` from your PATH. The commands below show an older GCC 8 installation for reference.

```
$ wget https://developer.arm.com/-/media/Files/downloads/gnu-rm/8-2018q4/gcc-arm-none-eabi-8-2018-q4-major-linux.tar.bz2
$ sudo tar -C /usr/local -xf gcc-arm-none-eabi-8-2018-q4-major-linux.tar.bz2
$ export PATH=/usr/local/gcc-arm-none-eabi-8-2018-q4-major/bin:$PATH
$ sudo apt install -y dfu-util 7zip   # use p7zip-full on older Debian/Ubuntu releases
```

```
$ 7z x ChibiOS.7z
$ make TARGET=F072                    # NanoVNA-H  -> build/H.bin
$ make clean && make TARGET=F303      # NanoVNA-H4 -> build/H4.bin (or pass BUILDDIR=build-f303 to keep both)
```

To run the host regression test suite:

```
$ ./tests/host/run.sh
```

SD scripts accept CR, LF or CRLF. The loader stops before executing an overlong line (maximum 63 characters in `config.ini`, 127 in browser scripts). Earlier commands remain in effect.



### Windows
Follow [these instructions](https://gnu-mcu-eclipse.github.io/install/)to install gnu-mcu-eclipse.

Existing Code as Makefile Projiect.
Project > Properties > C/C++ Build > Setting:
Confirm that Toolchains is "GNU MCU Eclipse ARM Embedded GCC (arm-none-eabi-gcc)"

Project > Properties > C/C++ Build > Tool Chain Editor:
```
Current toolchain: ARM Cross GCC
Current builder: Gnu Make Builder
```

 Build Project.



当前版本源码基于**[DiSlord](https://github.com/DiSlord)**的源码修改，如果编译失败，请参考[NanoVNA-D](https://github.com/DiSlord/NanoVNA-D)的说明

The source code of the current version is based on the source code modification of **[DiSlord](https://github.com/DiSlord)**. If the compilation fails, please refer to [NanoVNA-D](https://github.com/DiSlord/NanoVNA- D) Description

https://github.com/DiSlord/NanoVNA-D/issues/1#issuecomment-698945620



### Debug use  Eclipse + cmsis-dap +openocd
Debugger Configurations > GBD OpenOCD Debugging, Double click to create a new setting, Select “Debugger“ label, add  config option.
```
-f NanoVNA_DAP.cfg
```





感谢[edy555](https://github.com/edy555)创建了这个项目，所有软件版权归edy555所有。
 Thanks to [edy555](https://github.com/edy555) for creating this project, all software copyrights are owned by edy555
[https://github.com/ttrftech/NanoVNA](https://github.com/ttrftech/NanoVNA)；
感谢[cho45](https://github.com/cho45)对项目做出重大改进。
Thanks to cho45 for making major improvements to the project. [https://github.com/cho45/NanoVNA](https://github.com/cho45/NanoVNA) 

感谢[DiSlord](https://github.com/DiSlord)对项目的持续改进。
Thanks to [DiSlord](https://github.com/DiSlord) for continuous improvement of the project https://github.com/DiSlord/NanoVNA-D.

以下为原项目自述
==========================================================
The following is the original project readme
==========================================================
# About

NanoVNA is very tiny handheld Vector Network Analyzer (VNA). It is standalone with lcd display, portable device with battery. This project aim to provide an RF gadget but useful instrument for enthusiast.

This repository contains source of NanoVNA firmware.

## [](https://github.com/ttrftech/NanoVNA#prepare-arm-cross-tools)Prepare ARM Cross Tools

**UPDATE**: Recent gcc version works to build NanoVNA, no need old version.

### [](https://github.com/ttrftech/NanoVNA#macosx)MacOSX

Install cross tools and firmware updating tool.

```
$ brew tap px4/px4
$ brew install gcc-arm-none-eabi-80
$ brew install dfu-util

```

### [](https://github.com/ttrftech/NanoVNA#linux-ubuntu)Linux (ubuntu)

Download arm cross tools from [here](https://developer.arm.com/tools-and-software/open-source-software/developer-tools/gnu-toolchain/gnu-rm/downloads).

```
$ wget https://developer.arm.com/-/media/Files/downloads/gnu-rm/8-2018q4/gcc-arm-none-eabi-8-2018-q4-major-linux.tar.bz2
$ sudo tar -C /usr/local -xf gcc-arm-none-eabi-8-2018-q4-major-linux.tar.bz2
$ export PATH=/usr/local/gcc-arm-none-eabi-8-2018-q4-major/bin:$PATH
$ sudo apt install -y dfu-util 7zip   # use p7zip-full on older Debian/Ubuntu releases

```

## [](https://github.com/ttrftech/NanoVNA#fetch-source-code)Fetch source code

Extract the bundled ChibiOS archive after cloning (do not use `git submodule update`):

```
$ 7z x ChibiOS.7z

```

## [](https://github.com/ttrftech/NanoVNA#build)Build

Run `make` in the repository root (`TARGET=F072` for NanoVNA-H -> `build/H.bin`, `TARGET=F303` for NanoVNA-H4 -> `build/H4.bin`). Run `make clean` before switching `TARGET` (or pass a separate `BUILDDIR=...`):

```
$ make TARGET=F072
# Clean before building a different target into the default build/ directory:
$ make clean && make TARGET=F303

```

### [](https://github.com/ttrftech/NanoVNA#build-firmware-using-docker)Build firmware using docker

Using [this docker image](https://cloud.docker.com/u/edy555/repository/docker/edy555/arm-embedded) without installing arm toolchain.

```
$ cd NanoVNA
$ docker run -it --rm -v $(PWD):/work edy555/arm-embedded:8.2 make

```

## [](https://github.com/ttrftech/NanoVNA#flash-firmware)Flash firmware

First, make device enter DFU mode by one of following methods.

*   Jumper BOOT0 pin at powering device
*   Select menu Config->DFU (needs recent firmware)

Then, flash firmware using dfu-util via USB.

```
$ dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D build/H.bin   # or build/H4.bin for NanoVNA-H4

```

Or simply use make.

```
$ make flash

```

## [](https://github.com/ttrftech/NanoVNA#control-from-pc)Control from PC

See [python directory](https://github.com/ttrftech/NanoVNA/blob/master/python/README.md).

## [](https://github.com/ttrftech/NanoVNA#note)Note

Hardware design material is disclosed to prevent bad quality clone. Please let me know if you would have your own unit.

## [](https://github.com/ttrftech/NanoVNA#reference)Reference

*   [Schematics](https://github.com/ttrftech/NanoVNA/blob/master/doc/nanovna-sch.pdf)
*   [PCB Photo](https://github.com/ttrftech/NanoVNA/blob/master/doc/nanovna-pcb-photo.jpg)
*   [Block Diagram](https://github.com/ttrftech/NanoVNA/blob/master/doc/nanovna-blockdiagram.png)
*   Kit available from [https://ttrf.tk/kit/nanovna](https://ttrf.tk/kit/nanovna)

## [](https://github.com/ttrftech/NanoVNA#credit)Credit

*   [@edy555](https://github.com/edy555)

### [](https://github.com/ttrftech/NanoVNA#contributors)Contributors

*   [@hugen79](https://github.com/hugen79)
*   [@cho45](https://github.com/cho45)
