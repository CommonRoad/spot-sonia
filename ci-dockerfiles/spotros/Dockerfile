FROM ros:melodic

RUN apt-get update \
    && apt-get install -y -qq \
        doxygen \
        wget \
        ros-melodic-jsk-rviz-plugins \
    && rm -rf /var/lib/apt/lists/*
RUN mkdir -p ~/ws/src

RUN wget -O cmakeInstallScript.sh https://github.com/Kitware/CMake/releases/download/v3.20.1/cmake-3.20.1-linux-x86_64.sh --no-check-certificate \
    && chmod +x cmakeInstallScript.sh \
    && ./cmakeInstallScript.sh --skip-license --prefix=/usr \
    && rm cmakeInstallScript.sh
