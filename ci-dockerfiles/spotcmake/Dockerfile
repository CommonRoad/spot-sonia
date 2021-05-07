FROM ubuntu:20.04

## the following two lines are required to make tzdata configuration non-interactive
ENV TZ=Europe/Berlin
RUN ln -snf /usr/share/zoneinfo/$TZ /etc/localtime && echo $TZ > /etc/timezone

RUN apt-get update \
    && apt-get install -y -qq \
        build-essential \
        wget \
        doxygen \
        gcovr \
        python3-pip \
        git \
        libboost-dev \
        libboost-filesystem-dev \
        libboost-system-dev \
        libboost-program-options-dev \
    && rm -rf /var/lib/apt/lists/*

RUN wget -O cmakeInstallScript.sh https://github.com/Kitware/CMake/releases/download/v3.20.1/cmake-3.20.1-linux-x86_64.sh --no-check-certificate \
    && chmod +x cmakeInstallScript.sh \
    && ./cmakeInstallScript.sh --skip-license --prefix=/usr \
    && rm cmakeInstallScript.sh

