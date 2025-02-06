# Infinite Improbability Controller

## TO-DOs

- touch all packages (starting with nav2_iic_interfaces) and change the name from `GiveWaypointsToMpc.srv` to `GiveGlobalPathToMpc` and keep renaming 
`waypoints` to `GlobalPath` almost everywhere. If the global path consists of a list of paths, then we are in the mode of 


## Table of Contents
1. [About this repository](#about-this-repository)
2. [Getting started](#getting-started)
3. [Building and Running](#building-and-running)
4. [Steps to create a new combined package from scratch](#steps-to-create-a-new-combined-package-from-scratch)


## About this repository

## Getting started

## Building and Running

Casadi does not build naturally using `colcon`. To build either

```bash
cd ws
colcon build --cmake-args -DWITH_IPOPT=ON -DWITH_OPENMP=ON -DWITH_THREAD=ON
```

which will pass the correct arguments to all packages built by `colcon`, including `casadi`. This will lead to some warnings

```bash
CMake Warning:
  Manually-specified variables were not used by the project:

    WITH_IPOPT
    WITH_OPENMP
    WITH_THREAD
```

which probably will not hurt. Alternatively, copy this file into the `infinite_improbability_controller/casadi`-directory:

```bash
{
  "cmake-args": [ "-DWITH_IPOPT=ON", "-DWITH_OPENMP=ON", "-DWITH_THREAD=ON"]
}
```

with name `colcon.pkg` and then simply `colcon build`.

## Steps to create a new combined package from scratch
