# Meteor Decoder

> **This is a fork of [Digitelektro/MeteorDemod](https://github.com/Digitelektro/MeteorDemod) that uses much less memory.**
> It was made to run on a Raspberry Pi Zero 2 W (512 MB) without running out of memory. The decoding is unchanged;
> the work is in how the pictures are built, projected and saved. See [About this fork](#about-this-fork) below.
> Everything else in this readme is the original project's.

This project is intended to be a cross platform software to decode METEOR M2 weather satellite data into images. Input file can be ".S" (soft samples) or ".wav" file.
It was created for educational purposes, to learn about satellite communications, how to decode QPSK modulated signals, GIS experiements and all the other stuff that was involved in this project. 

The project is based on 

[http://jmfriedt.free.fr/glmf_meteor_eng.pdf](http://jmfriedt.free.fr/glmf_meteor_eng.pdf)

[https://github.com/infostellarinc/starcoder/tree/master/gr-starcoder/lib/meteor](https://github.com/infostellarinc/starcoder/tree/master/gr-starcoder/lib/meteor)

[https://github.com/artlav/meteor_decoder](https://github.com/artlav/meteor_decoder)

[https://lucasteske.dev/satcom-projects/satellite-projects](https://lucasteske.dev/satcom-projects/satellite-projects)

[https://github.com/dbdexter-dev/meteor_demod](https://github.com/dbdexter-dev/meteor_demod)

[https://github.com/AlexandreRouma/SDRPlusPlus](https://github.com/AlexandreRouma/SDRPlusPlus)

# Detailed tutorial

Thanks to ZL4MDE for the [nice tutorial](https://kiwiweather.com/index.php/2022/12/17/meteordemod-tutorial-for-meteor-m-2/) he wrote about meteordemod. You can find information how to setup a PC for using meteordemod and detailed information about the settings in the settings.ini.

Currently supported outputs are raw channel images, RGB images, IR images. Output projection modes are rectified image, Mercator and Azimuthal Equidistant projection.

## Install using deb package (Only for Raspberry PI)
I've created a debian package for raspberry pi users. There is a limitation though, user home folder must be "/home/pi". 

```
sudo apt install python3-opencv
sudo apt install ./MeteorDemod-x.x.x-Linux.deb
```


## Build and install from sources
For the development QT creator is used, but the qmake is maintained only for windows.

CMAKE is the build system to compile the project. Tested on Windows and Linux(ubuntu, raspbian)

OpenCV must be installed on the system. Required OpenCV modules: core, imgcodecs, imgproc

First install all dependencies:

```
sudo apt install python3-dev python3-pip -y
sudo apt install cmake build-essential pkg-config git -y
sudo apt install libatlas-base-dev liblapacke-dev gfortran -y
```

Build opencv from sources:

```
git clone --depth=1 https://github.com/opencv/opencv.git
cd opencv/
mkdir build && cd build
cmake ../  -DBUILD_LIST=core,imgproc,imgcodecs -DCMAKE_INSTALL_PREFIX=/usr/local -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF -DCMAKE_SHARED_LINKER_FLAGS=-latomic
make -j4
sudo make install
```

Or install it:

```
sudo apt install libopencv-dev python3-opencv -y
```


Then build and install MeteorDemod:

```
git clone --depth=1 https://github.com/Digitelektro/MeteorDemod.git
cd MeteorDemod
git submodule update --init --recursive
mkdir build && cd build
cmake ../
make -j4
sudo make install
```

## Usage
Input parameters:

-sat --satellite Satellite settings name from settings.ini

-t --tle        Two-line element set (TLE) file for calculating overlays

-i --input      Input *.S file or *.wav

-o --output     Optional, folder where generated files will be saved

-f --format     Optional, format of the output images (jpg, bmp, png), default: bmp

-d --date       Optional, specify date for decoding older files (format: dd-mm-yyyy)

-m --mode       Specify modulation type (qpsk or oqpsk, default: qpsk)

-int --int      Deinterleave, needed for 80k mode

-diff --diff    Differential decode, may need for newer satellites

Other settings can be found in the settings.ini file.

### Example command for 80k mode Meteor M2-3: 

``` meteordemod -m oqpsk -int 1 -diff 1 -s 80e3 -sat METEOR-M-2-3 -i input_baseband.wav -t weather.tle -o ./```


# About this fork

## Why

On a Raspberry Pi Zero 2 W (512 MB of RAM, about 416 MB usable) a full-scale daytime Meteor pass needed
around 480 MB at its peak. The Pi swapped heavily, and once froze completely when its SD card stopped
responding under the load. The cause was not the decoding but the way the pictures are made: every picture
type was held in memory in full colour, the projection map was stored for every output pixel, and the decoder
kept six bytes per pixel for all six channels even though a pass only sends three.

## Results

Measured on a Raspberry Pi Zero 2 W (Raspberry Pi OS Bookworm, 64-bit, OpenCV 4.6) with the same full-scale
recording of a 59-degree daytime Meteor M2-3 pass (`ProjectionScale=1`), making the 221, 224, 67 and thermal
pictures in the azimuthal equidistant projection, plus the usual intermediate BMP files. "Peak memory" is the
program's resident memory plus swap at its highest point.

| | Original 2.6.5 | This fork, `CoarseProjectionMap=true` (default) | This fork, `CoarseProjectionMap=false` |
|---|---|---|---|
| Peak memory | 477 MB | **99 MB** | **93 MB** |
| Time | 93 s | **25 s** | 68 s |
| Free memory on the Pi at the worst moment | 5 MB | 209 MB | 209 MB |
| Pictures | | look the same (55-60 dB PSNR against the original) | **byte-identical** to the original |
| **Memory saved** | | **378 MB less (-79%), 4.8 times less** | **384 MB less (-80%), 5.1 times less** |
| **Time saved** | | **68 s faster (-73%), 3.7 times as fast** | **25 s faster (-27%), 1.4 times as fast** |

How it got there, one change at a time (each line is one commit):

| Change | Peak memory | Memory saved vs original | Time | Time saved vs original | Pictures |
|---|---|---|---|---|---|
| Original | 477 MB | | 93 s | | |
| Build the projection map in bands of rows | 325 MB | 152 MB (-32%) | 86 s | 7 s (-8%) | identical |
| Store the map every 4th pixel and fill in between | 217 MB | 260 MB (-55%) | 41 s | 52 s (-56%) | 55-60 dB PSNR |
| Warp each channel once; `CoarseProjectionMap` setting | 221 / 327 MB | 256 / 150 MB (-54% / -31%) | 42 / 91 s | 51 / 2 s (-55% / -2%) | unchanged |
| Build one picture at a time, free the channel data early | 180 / 261 MB | 297 / 216 MB (-62% / -45%) | 40 / 90 s | 53 / 3 s (-57% / -3%) | unchanged |
| Write the projected pictures band by band into the JPEGs | 145 / 219 MB | 332 / 258 MB (-70% / -54%) | 31 / 75 s | 62 / 18 s (-67% / -19%) | unchanged |
| Build the pictures one channel at a time; return freed memory | 100 / 194 MB | 377 / 283 MB (-79% / -59%) | 25 / 71 s | 68 / 22 s (-73% / -24%) | unchanged |
| Exact map: work out each band when it is drawn | 99 / 93 MB | 378 / 384 MB (-79% / -80%) | 25 / 68 s | 68 / 25 s (-73% / -27%) | unchanged |

Where there are two figures, the first is with `CoarseProjectionMap=true` and the second with `false`.
"Unchanged" means every output file is byte-identical to the build before.

## What changed

**The projection map.** The thin-plate-spline transformation was evaluated for every output pixel in one call,
with the list of points and the result held at once (about 225 MB for a 3857 x 3650 picture), and the map was
then kept as two full-size float arrays (another 112 MB).
- With `CoarseProjectionMap=true` the map is worked out every 4th pixel and filled in by bilinear interpolation,
  a band of rows at a time, while drawing. The map is smooth, so the pictures look the same; they agree with the
  original to 55-60 dB PSNR, and only a handful of the 14 million pixels differ by more than 4%.
- With `CoarseProjectionMap=false` every pixel is worked out exactly, as before, but only for the band being drawn,
  so nothing is stored. The pictures are byte-identical to the original program's.

**Pictures streamed straight to the files.** For each band of 64 rows the map is filled in once, every channel is
warped into it, each picture type is put together, the map overlay is drawn onto those rows, and the rows go
straight into a streaming JPEG writer (libjpeg, with the same settings `cv::imwrite` uses). No projected picture
is ever held in full.

**The map overlay, drawn band by band.** Graticules, borders, coastlines, cities, the receiver marker and the
watermark only depend on positions in the projected picture, so they are recorded once per pass (`DrawList` in
`imageproc/canvas.h`) and replayed onto each band. Anything that crosses a band edge is drawn on a patch that holds
all of it, so lines and anti-aliased text come out exactly as they would on the whole picture. `ShapeRenderer` and
`drawWatermark` now draw onto a `Canvas`; their `cv::Mat` versions still work.

**Warp each channel once.** The 221, 224 and 67 pictures are only mixes of three channels, so each channel is
warped once and the pictures are assembled from the warped channels, instead of warping three-colour pictures
(12 warps instead of 3).

**One channel at a time.** The decoder now stores each channel separately, in chunks of 8 rows, and only for the
channels that are actually sent (the original reserved 6 bytes per pixel for all six channels and copied the whole
store whenever it grew). The steps before projection (filling missing lines, sharpening, histogram equalisation,
the infrared inversion) work on single channels. Missing lines are still detected per picture combination exactly
as before. The intermediate BMP files are written row by row, and the thermal picture is coloured band by band,
only for the source rows each band reads.

**Freed memory is given back.** glibc keeps large freed blocks in its own heap after the first one, so memory
freed between steps was not really freed. The program now sets `M_MMAP_THRESHOLD` and `M_TRIM_THRESHOLD` with
`mallopt` at start-up.

**Memory log.** Each step prints a line such as

```
[memory] 7.7 s, 90 MB in use (0 MB swapped), resident peak 94 MB: projection maps calculated
```

so you can see where the memory goes on your own machine.

## When the low-memory path is used

The streaming path is used for Meteor passes that send channels 64, 65 and 67 (as Meteor M2-3 and M2-4 do at the time
of writing) when:

- the output format is `jpg`,
- `SpreadImage=false`, and
- `AddRainOverlay=false`.

Otherwise the program works as before (still with the lower-memory projection map). Composite images are made the
original way; switch them off (`GenerateComposite...=false`) on small machines.

## The new setting

In `settings.ini`, section `[Program]`:

```
#Work the projection out every 4th pixel and fill in between: much less memory and faster, pictures look the same.
#false = work out every pixel exactly (identical to the original program)
CoarseProjectionMap=true
```

If the setting is missing it defaults to `true`.

## Building this fork

As for the original (see below), with one more library, libjpeg:

```
sudo apt install libjpeg-dev
git clone https://github.com/ozeraser/MeteorDemod.git
cd MeteorDemod
git submodule update --init --recursive
mkdir build && cd build
cmake ../
make -j4
```

Building on a Pi Zero is slow; cross-compiling on a PC is quicker. On Debian 12 (x86-64) for a Raspberry Pi with
Raspberry Pi OS Bookworm 64-bit:

```
sudo dpkg --add-architecture arm64 && sudo apt update
sudo apt install crossbuild-essential-arm64 cmake git libopencv-dev:arm64 libjpeg-dev:arm64
cat > ~/aarch64.cmake <<EOF
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
set(CMAKE_LIBRARY_ARCHITECTURE aarch64-linux-gnu)
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
EOF
export CC=aarch64-linux-gnu-gcc CXX=aarch64-linux-gnu-g++   # also needed for the bundled libraries
mkdir build && cd build
cmake .. -DCMAKE_TOOLCHAIN_FILE=$HOME/aarch64.cmake -DCMAKE_BUILD_TYPE=Release
make -j4
```

Copy `build/meteordemod` to the Pi (for example over `/usr/local/bin/meteordemod`, keeping the original as a
backup). The Pi needs the same OpenCV version (4.6 on Bookworm) and libjpeg62-turbo, which Raspberry Pi OS has.

## How it was checked

Every change was tested on the Pi against the same saved recording, comparing every output file with `cmp` (and
PSNR where the coarse map changes pixels), while sampling the program's memory twice a second. It is in use
by [raspberry-noaa-v2](https://github.com/jekhokie/raspberry-noaa-v2) on a Pi Zero 2 W for live passes since
December 2026.

## Development
Master branch is for the latest stable version, beta branch for beta versions, development is ongoing on other branches.
 
## Example Outputs

### Spreaded Image

![Spreaded Image](media/spreaded.jpg)

### Mercator projection

![Mercator Image](media/mercator.jpg)

### Azimuthal Equidistant projection

![Equidistant Image](media/equidistant.jpg)

### IR Image

![IR Image](media/equidistant_IR.jpg)

### Temperature Image

![Temperature Image](media/equidistant_thermal.jpg)

### Composite IR Image

![IR Composite Image](media/equidistant_ir_composite.jpg)