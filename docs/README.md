<div align="center">

# Installation Guide
</div>

## Introduction
This page briefly introduces how to install some core dependecies. Please refer to the official instructions for complete installation.

* [CasADi](#casadi)
* [Pinocchio](#pinocchio)
* [Crocoddyl](#crocoddyl)

## CasADi

### 1. [IPOPT](https://coin-or.github.io/Ipopt/INSTALL.html) for CasADi

*1)* Install dependencies:
```
sudo apt install libblas-dev liblapack-dev libmetis-dev
```

*2)* Download the package:
```
wget https://www.coin-or.org/download/source/Ipopt/Ipopt-3.12.7.zip 
unzip Ipopt-3.12.7.zip
```

*3)* Prepare [HSL](https://github.com/coin-or-tools/ThirdParty-HSL.git) files:

* Download Coin-HSL Archive after ordering in the [website](https://licences.stfc.ac.uk/product/coin-hsl-archive) (free for personal use). 

* Unzip and rename the directory `coinhsl-x.y.z` to `coinhsl`.

* Copy the folder `coinhsl` to the path `$(your Ipopt path)/ThirdParty/HSL`.


*4)* Build and install IPOPT:
```
cd $(your Ipopt path)
mkdir build && cd build
../configure --prefix /usr/local                        #x86
#../configure --prefix /usr/local --build=arm-linux     #arm

sudo make -j8
sudo make test
sudo make install
```

### 2. [qpOASES](https://github.com/coin-or/qpOASES.git) for CasADi
Clone the repo, build and install:
```
git clone -b releases/3.2.1 --recursive https://github.com/coin-or/qpOASES.git
cd qpOASES && mkdir build && cd build
sudo cmake .. -DCMAKE_CXX_FLAGS="-fPIC"

sudo make -j8
sudo make install
```
The tag `-fPIC` is to handle the error of `relocation R_X86_64_PC32`.

### 3. [CasADi](https://github.com/casadi/casadi/wiki/InstallationLinux) - optimization and differentiation

*1)* Install dependencies:
```
sudo apt install gcc g++ gfortran git cmake liblapack-dev pkg-config --install-recommends

sudo apt install ipython3 python3-dev python3-numpy python3-scipy python3-matplotlib --install-recommends

sudo apt install swig --install-recommends
```

*2)* Build CasADi with Python3, IPOPT, qpOASES, LAPACK:
```
git clone -b 3.5.5.1 --recursive https://github.com/casadi/casadi.git
cd casadi && mkdir build && cd build
sudo cmake .. -DWITH_PYTHON=ON -DWITH_PYTHON3=ON -DWITH_IPOPT=ON -DWITH_QPOASES=ON -DWITH_NO_QPOASES_BANNER=ON -DWITH_LAPACK=ON -DWITH_EXAMPLES=OFF

sudo make -j8
sudo make install
```


## Pinocchio

### 1. [EigenPy](https://github.com/stack-of-tasks/eigenpy.git) - bindings between Numpy and Eigen

Clone the repo, build and install:
```
git clone -b v3.7.0 --recursive https://github.com/stack-of-tasks/eigenpy.git
cd eigenpy && mkdir build && cd build
sudo cmake .. -DPYTHON_EXECUTABLE=/usr/bin/python3 
sudo make -j8
sudo make install
```

### 2. [HPP-FCL](https://github.com/coal-library/coal.git) - collision library

Clone the repo (**v3.0.0**), build and install:
```
git clone -b v3.0.0 --recursive https://github.com/coal-library/coal.git
cd coal && mkdir build && cd build
sudo cmake .. -DCOAL_BACKWARD_COMPATIBILITY_WITH_HPP_FCL=ON -DPYTHON_EXECUTABLE=/usr/bin/python3
sudo make -j8
sudo make install
```
Ingore the possible warning `Please update your includes from 'hpp/fcl' to 'coal'`.

### 3. [Pinocchio](https://github.com/stack-of-tasks/pinocchio.git) - rigid body algorithms

*1)* Clone the repo (**v3.4.0**) and create the build directory:
```
git clone -b v3.4.0 --recursive https://github.com/stack-of-tasks/pinocchio.git
cd pinocchio && mkdir build && cd build
```

*2)* Build Pinocchio with Python3, CasADi, HPP-FCL, EigenPy, and OpenMP:
```
sudo cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local -DPYTHON_EXECUTABLE=/usr/bin/python3 -DBUILD_PYTHON_INTERFACE=ON -DBUILD_WITH_CASADI_SUPPORT=ON -DBUILD_WITH_COLLISION_SUPPORT=ON -DBUILD_WITH_OPENMP_SUPPORT=ON

sudo make -j8
sudo make install
```

*3)* Set environment variables

Run `sudo gedit ~/.bashrc` and add the following lines:
```
# Set Pinocchio
export PATH=/usr/local/bin:$PATH
export PKG_CONFIG_PATH=/usr/local/lib/pkgconfig:$PKG_CONFIG_PATH
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
export PYTHONPATH=/usr/local/lib/python3.8/site-packages:$PYTHONPATH
export CMAKE_PREFIX_PATH=/usr/local:$CMAKE_PREFIX_PATH
```
`PYTHONPATH` depends on your system. The path might use `pythonX` or `pythonX.Y`, and `site-packages` or `dist-packages`. Run `source ~/.bashrc` to make configuration work.


## Crocoddyl

### 1. [example-robot-data](https://github.com/gepetto/example-robot-data.git)
Clone the repo, build and install:
```
git clone --recursive https://github.com/gepetto/example-robot-data.git
cd example-robot-data && mkdir build && cd build
sudo cmake .. -DPYTHON_EXECUTABLE=/usr/bin/python3 
sudo make -j8
sudo make install
```

### 2. [Crocoddyl](https://github.com/loco-3d/crocoddyl.git) - optimal control library

*1)* Clone the repo (**v3.0.0**) and create the build directory:
```
git clone -b v3.0.0 --recursive https://github.com/loco-3d/crocoddyl.git
cd crocoddyl && mkdir build && cd build
```

*2)* Make sure the prerequisites Pinocchio, Eigen, EigenPy have been installed.

*3)* Build Crocoddyl with Python3 and OpenMP:
```
sudo cmake .. -DPYTHON_EXECUTABLE=/usr/bin/python3 -DBUILD_WITH_MULTITHREADS=ON
sudo make -j8
sudo make install
```

🔔 **NOTE:** 

* HPP-FCL, Pinocchio, and Crocoddyl should be installed in correct versions.

* Add `#include <pinocchio/collision/collision.hpp>` in `crocoddyl/include/crocoddyl/multibody/residuals/pair-collision.hxx` to avoid possible errors when using`pinocchio::computeCollisions` and `pinocchio::computeDistances`.
