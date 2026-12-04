# Windows MinGW64 一键编译官方 rplidar_sdk + 前方180度聚类模块 + 测试与示例程序
$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $MyInvocation.MyCommand.Path
$MingwBin = "C:\Work\Dev-Cpp\MinGW64\bin"
if (Test-Path $MingwBin) {
    $env:Path = "$MingwBin;$env:Path"
}

$SdkDir   = Join-Path $Root "rplidar_sdk\sdk"
$BuildDir = Join-Path $Root "build_win"
$ObjDir   = Join-Path $BuildDir "obj"
New-Item -ItemType Directory -Force -Path $ObjDir | Out-Null

# 为 MinGW 补齐官方 SDK Win32 层依赖的 3 处 MSVC 宏，不改动 rplidar_sdk 源码
$CompatHeader = Join-Path $BuildDir "mingw_compat.h"
@'
#pragma once
#define _WIN32_WINNT 0x0600
#define WINVER 0x0600
#define _stdcall __stdcall
#include <winsock2.h>
#include <ws2tcpip.h>
#ifndef AI_NUMERICSERV
#define AI_NUMERICSERV 0x00000008
#endif
#ifdef __cplusplus
#include <cstddef>
using std::nullptr_t;
#endif
'@ | Set-Content -Encoding ASCII $CompatHeader

$SdkSrcs = @(
    "$SdkDir\src\sl_lidar_driver.cpp",
    "$SdkDir\src\hal\thread.cpp",
    "$SdkDir\src\sl_crc.cpp",
    "$SdkDir\src\sl_serial_channel.cpp",
    "$SdkDir\src\sl_lidarprotocol_codec.cpp",
    "$SdkDir\src\sl_async_transceiver.cpp",
    "$SdkDir\src\sl_tcp_channel.cpp",
    "$SdkDir\src\sl_udp_channel.cpp",
    "$SdkDir\src\dataunpacker\dataunpacker.cpp",
    "$SdkDir\src\dataunpacker\unpacker\handler_capsules.cpp",
    "$SdkDir\src\dataunpacker\unpacker\handler_hqnode.cpp",
    "$SdkDir\src\dataunpacker\unpacker\handler_normalnode.cpp",
    "$SdkDir\src\arch\win32\net_serial.cpp",
    "$SdkDir\src\arch\win32\net_socket.cpp",
    "$SdkDir\src\arch\win32\timer.cpp"
)

$SdkLib = Join-Path $BuildDir "libsl_lidar_sdk.a"
if (-not (Test-Path $SdkLib)) {
    Write-Host "[1/4] Compiling Slamtec rplidar_sdk static library..."
    $SdkObjs = @()
    foreach ($s in $SdkSrcs) {
        $name = [System.IO.Path]::GetFileNameWithoutExtension($s)
        $obj  = Join-Path $ObjDir "sdk_$name.o"
        $SdkObjs += $obj
        & g++ -std=c++11 -O2 -w -D_WIN32 -DWIN32 -include "$CompatHeader" `
            -I"$SdkDir\include" -I"$SdkDir\src" `
            -I"$SdkDir\src\dataunpacker" -I"$SdkDir\src\dataunpacker\unpacker" `
            -c "$s" -o "$obj"
        if ($LASTEXITCODE -ne 0) { throw "Failed to compile SDK file: $s" }
    }
    & ar rcs "$SdkLib" $SdkObjs
    if ($LASTEXITCODE -ne 0) { throw "Failed to archive libsl_lidar_sdk.a" }
} else {
    Write-Host "[1/4] Reusing cached libsl_lidar_sdk.a (delete build_win to rebuild SDK)."
}

Write-Host "[2/4] Compiling lidar_c1_front_cluster module (strict -Wall -Wextra)..."
$ModObj = Join-Path $ObjDir "lidar_c1_front_cluster.o"
& g++ -std=c++11 -O2 -Wall -Wextra -D_WIN32 -DWIN32 `
    -I"$SdkDir\include" -I"$Root\src" `
    -c "$Root\src\lidar_c1_front_cluster.cpp" -o "$ModObj"
if ($LASTEXITCODE -ne 0) { throw "Failed to compile lidar_c1_front_cluster.cpp" }

Write-Host "[3/4] Linking main_demo.exe and test_cluster_sim.exe..."
$DemoExe = Join-Path $BuildDir "main_demo.exe"
& g++ -std=c++11 -O2 -Wall -Wextra -D_WIN32 -DWIN32 `
    -I"$SdkDir\include" -I"$Root\src" `
    "$Root\examples\main_demo.cpp" "$ModObj" "$SdkLib" -lws2_32 -lwinmm -o "$DemoExe"
if ($LASTEXITCODE -ne 0) { throw "Failed to link main_demo.exe" }

$TestExe = Join-Path $BuildDir "test_cluster_sim.exe"
& g++ -std=c++11 -O2 -Wall -Wextra -D_WIN32 -DWIN32 `
    -I"$SdkDir\include" -I"$Root\src" `
    "$Root\examples\test_cluster_sim.cpp" "$ModObj" "$SdkLib" -lws2_32 -lwinmm -o "$TestExe"
if ($LASTEXITCODE -ne 0) { throw "Failed to link test_cluster_sim.exe" }

Write-Host "[4/4] Running offline simulation verification..."
& "$TestExe"
if ($LASTEXITCODE -ne 0) { throw "Simulation tests failed!" }
