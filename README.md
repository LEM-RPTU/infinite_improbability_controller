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

CasADi is built by the `casadi_vendor` package, which enables IPOPT, OpenMP and threads. No extra arguments are needed:

```bash
git submodule update --init --recursive
sudo apt install coinor-libipopt-dev
cd ws
colcon build
```

The MPC problem is generated in Python, so the matching Python package is needed as well:

```bash
pip install "casadi==3.6.6"
```

## Steps to create a new combined package from scratch
