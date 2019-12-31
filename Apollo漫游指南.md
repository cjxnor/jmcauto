# Apollo 漫游指南

# The Hitchhiker's Guide to the Apollo

> 本文档使用markdown语法编辑，为达到最佳显示效果，请使用markdown编辑器打开，推荐在安装Apollo内核后安装Typora，命令如下：
>
> ```shell
> # 下两条命令二选一
> # sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-keys BA300B7755AFCFAE
> wget -qO - https://typora.io/linux/public-key.asc | sudo apt-key add -
>
> # 添加Typora源
> sudo add-apt-repository 'deb https://typora.io/linux ./'
> sudo apt-get update
>
> # 安装Typora
> sudo apt-get install typora
> ```

## 安装Ubuntu

1. 开机后按F2进入bios设置界面，boot选项中改成dual boot选项，efi device first选项enable，按F10保存重启

2. 开机后按F12选择U盘安装启动，使用UEFI安装方式（联网安装，安装语言建议英文）

## 配置 Ubuntu

### 替换更新源为清华源

**Ubuntu 14.04** 安装完成后替换系统更新源为国内镜像源。

1. 按 Ctrl + Alt + T 打开终端，输入以下命令：

   ```shell
   sudo cp /etc/apt/sources.list /etc/apt/sources.list.bak  #备份源
   sudo gedit /etc/apt/sources.list  #编辑源列表
   #复制井号后文字不影响命令
   ```

   > 如需使用 VIM ，在更新源结束后输入`sudo apt-get install vim`

2. 复制下列源完全替换之前的源：

   ```shell
   # 默认注释了源码镜像以提高 apt update 速度，如有需要可自行取消注释
   deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty main restricted universe multiverse
   # deb-src https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty main restricted universe multiverse
   deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-updates main restricted universe multiverse
   # deb-src https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-updates main restricted universe multiverse
   deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-backports main restricted universe multiverse
   # deb-src https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-backports main restricted universe multiverse
   deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-security main restricted universe multiverse
   # deb-src https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ trusty-security main restricted universe multiverse
   ```

3. 执行软件更新器

   ```shell
   sudo apt-get update  #更新列表
   sudo apt-get upgrade  #更新软件
   ```

### 安装内核

1. 打开终端，输入以下命令安装 Linux 4.4 内核：

   ```shell
   sudo apt-get install linux-generic-lts-xenial
   ```

2. 安装完成后输入 `sudo reboot` 命令重启系统

3. **拷贝内核及驱动文件夹**`install_drivers`到家目录`~/`后，输入以下命令：

   ```shell
   cd install_drivers
   tar -zxvf linux-4.4.32-apollo-1.5.5.tar.gz  #路径因人而异
   cd install
   sudo bash install_kernel.sh
   ```

4. 安装完成后输入 `sudo reboot` 命令重启系统

5. 重启后在终端输入：`cat /proc/version` 查看内核版本

   >添加 Ubuntu 对 exfat 的支持： `sudo apt-get install exfat-utils`

## 安装 NVIDIA 驱动、CUDA、cuDNN 工具

1. 打开终端，**进入`install_drivers`文件夹**，输入以下命令，安装NVIDIA显卡驱动：

   ```shell
   chmod +x ./NVIDIA-Linux-x86_64-375.39.run  #编辑权限
   sudo bash NVIDIA-Linux-x86_64-375.39.run --no-x-check -a -s --no-kernel-module
   ```

   >笔记本安装时需要在最后加上：`--no-opengl-files`

2. 输入以下命令，并根据提示安装 CUDA 工具：

   ```shell
   sudo chmod a+x ./cuda_8.0.61_375.26_linux.run  #编辑权限
   sudo bash cuda_8.0.61_375.26_linux.run --silent --toolkit --tmpdir=/dev
   #配置环境变量，见最后的配置系统环境变量
   #echo "export PATH=$PATH:/usr/local/cuda/bin" >> ${HOME}/.bashrc
   ```

3. 安装完成后输入`sudo reboot`命令重启系统，重启后在应用中能看到 NVIDIA 工具以及 CUDA 工具

4. 打开终端，**进入`install_drivers`文件夹**，输入以下命令安装 cuDNN 工具：

   ```shell
   tar -zxvf cudnn-8.0-linux-x64-v7.tgz
   sudo cp cuda/include/cudnn.h /usr/local/cuda/include
   sudo cp cuda/lib64/libcudnn* /usr/local/cuda/lib64
   sudo chmod a+r /usr/local/cuda/include/cudnn.h 
   sudo chmod a+r /usr/local/cuda/lib64/libcudnn*
   #用deb包安装cuDNN执行以下命令
   #sudo dpkg -i libcudnn7-dev_7.1.1.5-1+cuda8.0_amd64.deb
   ```

   完成后重启系统

## 根据工控机上的 CAN 卡选择安装的驱动

### 安装 ESC_CAN 驱动

1. **拷贝驱动文件到根目录下**，在终端中输入以下命令：

   ```shell
   sudo apt-get install dkms
   cd ~/esdcan-pcie402-linux-2.6.x-x86_64-3.10.3
   sudo su
   ```

2. 输入以下命令安装驱动：

   ```shell
   dkms add ./src
   dkms build esdcan-pcie402-linux-2.6.x-x86_64/3.10.3
   dkms install esdcan-pcie402-linux-2.6.x-x86_64/3.10.3
   ```

3. 创建索引节点：

   ```shell
   cd /dev
   sudo mknod --mode=a+rw can0 c 52 0
   ```

4. **关闭终端或者退出 root 用户 **

5. 拷贝 ESDCAN 库到 Apollo 文件夹（在 CAN 卡适配指南中）

## 一些系统配置

- 在系统设置Network中将第二个连接的IPV4 settings中，连接方式改为shared to other computers（网线连接工控机第二个网口可直接工控机）

- 安装vim、openssh等常用软件：

  ```shell
  sudo apt install vim openssh-server
  ```

## 安装配置Apollo-ROS

### 安装ROS Indigo

1. 打开终端，输入以下命令，添加ros清华镜像源及keys：

   ```shell
   sudo sh -c '. /etc/lsb-release && echo "deb http://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu/ `lsb_release -cs` main" > /etc/apt/sources.list.d/ros-latest.list'
   sudo apt-key adv --keyserver hkp://pool.sks-keyservers.net --recv-key 421C365BD9FF1F717815A3895523BAEEB01FA116
   ```

2. 执行软件更新器

   ```shell
   sudo apt-get update
   ```

   > 如果执行完毕后报错GPG error，解决办法：终端中输入以下命令：`sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-keys F42ED6FBAB17C654`

3. 输入以下命令，安装桌面完整版：

   ```shell
   sudo apt-get install ros-indigo-desktop-full
   sudo rosdep init  #可能会有网络问题，多试几次
   rosdep update  #同上
   ```

4. 修改`.bashrc`文件使终端打开时即自动配置好ROS环境变量

   ```shell
   source /opt/ros/indigo/setup.bash
   #配置ROS环境变量，见最后的配置系统环境变量
   #echo "source /opt/ros/indigo/setup.bash" >> ~/.bashrc
   #source ~/.bashrc
   ```

### 安装Apollo-platform

> 在https://github.com/ApolloAuto/apollo-platform/releases中可选择合适的发布版本下载

1. 备份安装好的ros目录：

   ```shell
   sudo mv /opt/ros/indigo /opt/ros/indigo.bk
   ```

2. **进入`install_drivers`文件夹**，解压apollo-platform文件并覆盖到已经安装好的`ros/indigo`目录中：

   ```shell
   tar -zxvf ros-indigo-apollo-2.1.2-x86_64.tar.gz
   sudo mv ros /opt/ros/indigo
   ```

## 安装protobuf

> 在https://github.com/protocolbuffers/protobuf/releases中可选择合适的发布版本下载（Apollo中版本为3.3.0）

1. 在终端中输入以下命令，安装protobuf的依赖包：

```
sudo apt-get install autoconf automake libtool curl make g++ unzip
```

2. **进入`install_drivers`文件夹**，输入以下命令安装protobuf：

```shell
tar -zxvf protobuf-cpp-3.3.0.tar.gz
cd protobuf-3.3.0
./configure --prefix=/usr
make
make check
sudo make install
sudo ldconfig
```

3. **进入`install_drivers`文件夹**，输入以下命令安装protobuf-python，

```shell
tar -zxvf protobuf-python-3.3.0.tar.gz
cd protobuf-python-3.3.0/python
python setup.py build
python setup.py test
sudo python setup.py install
```

### 安装catkin

sudo apt install python-pip

sudo pip install catkin-pkg==0.4.2

> 1. 如果下载的probuf版本与Apollo的不一样，可以拷贝需要的库到lib目录下，并配置环境变量
>2. 配置其他目录为检索目录：`Export LD_LIBRARY_PATH=/home/caros/kinglong/third_party:SLD_LIBRARY_PATH`

## 安装JDK及Bazel

### Ubuntu14需要手动安装JDK8

> Ubuntu16可跳过，直接apt安装

1. 输入以下命令，创建lib目录：

   ```shell
   sudo mkdir /usr/lib/jvm
   ```

2. **进入`install_drivers`文件夹**，直接解压jdk文件到lib目录:

   ```shell
   sudo tar -zxvf jdk-8u231-linux-x64.tar.gz -C /usr/lib/jvm
   ```

3. ~~修改`~/.bashrc`环境变量，在文件的末尾追加下面内容:~~（不执行这一步，见最后的配置环境变量）

   ```shell
   #配置JAVA环境变量，见最后的配置系统环境变量
   #export JAVA_HOME=/usr/lib/jvm/jdk1.8.0_231
   #export JRE_HOME=${JAVA_HOME}/jre
   #export CLASSPATH=.:${JAVA_HOME}/lib:${JRE_HOME}/lib
   #export PATH=${JAVA_HOME}/bin:$PATH
   ```

5. ~~设置系统默认jdk 版本:~~（不执行这一步，见最后的配置环境变量）

   ```shell
   #需先配置环境变量，见最后的配置系统环境变量
   #source ~/.bashrc  #使配置的环境变量立即生效

   #sudo update-alternatives --install /usr/bin/java java /usr/lib/jvm/jdk1.8.0_231/bin/java 300
   #sudo update-alternatives --install /usr/bin/javac javac /usr/lib/jvm/jdk1.8.0_231/bin/javac 300
   #sudo update-alternatives --install /usr/bin/jar jar /usr/lib/jvm/jdk1.8.0_231/bin/jar 300
   #sudo update-alternatives --install /usr/bin/javah javah /usr/lib/jvm/jdk1.8.0_231/bin/javah 300
   #sudo update-alternatives --install /usr/bin/javap javap /usr/lib/jvm/jdk1.8.0_231/bin/javap 300

   #sudo update-alternatives --config java
   ```
## 安装gflag

**进入`install_drivers`文件夹**，输入以下命令，安装gflag

```shell
tar -zxvf gflag-2.2.0.tar.gz
mkdir gflags-2.2.0/build
cd gflags-2.2.0/build
CXXFLAGS="-fPIC" cmake ..
make -j8
sudo make install
```

## 安装glog

进入`install_drivers`文件夹，输入以下命令，安装glog

```shell
tar -zxvf glog-0.3.5.tar.gz
cd glog-0.3.5
./configure
make -j8 CXXFLAGS='-Wno-sign-compare -Wno-unused-local-typedefs -D_START_GOOGLE_NAMESPACE_="namespace google {" -D_END_GOOGLE_NAMESPACE_="}" -DGOOGLE_NAMESPACE="google" -DHAVE_PTHREAD -DHAVE_SYS_UTSNAME_H -DHAVE_SYS_SYSCALL_H -DHAVE_SYS_TIME_H -DHAVE_STDINT_H -DHAVE_STRING_H -DHAVE_PREAD -DHAVE_FCNTL -DHAVE_SYS_TYPES_H -DHAVE_SYSLOG_H -DHAVE_LIB_GFLAGS -DHAVE_UNISTD_H'
sudo make install
```

## 配置系统环境变量

在终端中输入`sudo vim /etc/bash.bashrc`，在文件末尾添加下面的代码，修改全局的系统环境变量：

```shell
#set cuda environment
export PATH=$PATH:/usr/local/cuda/bin
#set oracle jdk environment
export JAVA_HOME=/usr/lib/jvm/jdk1.8.0_231
export JRE_HOME=${JAVA_HOME}/jre
export CLASSPATH=.:${JAVA_HOME}/lib:${JRE_HOME}/lib
export PATH=${JAVA_HOME}/bin:$PATH
#set ROS environment
source /opt/ros/indigo/setup.bash
```

在终端中输入以下代码，设置系统默认jdk版本：

```shell
source /etc/bash.bashrc  #使配置的环境变量立即生效

sudo update-alternatives --install /usr/bin/java java /usr/lib/jvm/jdk1.8.0_231/bin/java 300
sudo update-alternatives --install /usr/bin/javac javac /usr/lib/jvm/jdk1.8.0_231/bin/javac 300
sudo update-alternatives --install /usr/bin/jar jar /usr/lib/jvm/jdk1.8.0_231/bin/jar 300
sudo update-alternatives --install /usr/bin/javah javah /usr/lib/jvm/jdk1.8.0_231/bin/javah 300
sudo update-alternatives --install /usr/bin/javap javap /usr/lib/jvm/jdk1.8.0_231/bin/javap 300

sudo update-alternatives --config java
```

若是初次安装jdk,会有下面的提示：

```
There is only one alternative in link group java (providing /usr/bin/java): 
 /usr/lib/jvm/jdk1.7.0_60/bin/java
```

### 安装Bazel

**进入`install_drivers`文件夹**，输入以下命令，安装Bazel：

```shell
sudo bash bazel-0.5.3-installer-linux-x86_64.sh
```

## 安装proj.4

**进入`install_drivers`文件夹**，输入以下命令，安装proj.4：

```shell
sudo apt install sqlite3
tar -zxvf proj-4.9.3.tar.gz
cd proj-4.9.3
./configure --prefix=/user
make
make check
sudo make install
```

## 安装libusb(未完成)

```shell
sudo apt install libleveldb-dev
sudo apt install libudev-dev
tar -zxvf
cd
./configure
make
sudo make install
```

