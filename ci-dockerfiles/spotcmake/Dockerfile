FROM gcc:9

RUN apt-get purge -y cmake
RUN apt-get update
RUN apt-get install gcovr
RUN apt-get install -y libboost-dev
RUN apt-get install -y python3-pip
RUN python3 -m pip install gcovr

WORKDIR /tmp/cmake
RUN wget https://cmake.org/files/v3.14/cmake-3.14.0.tar.gz && \
    tar -xzvf cmake-3.14.0.tar.gz > /dev/null

WORKDIR cmake-3.14.0
RUN ./bootstrap > /dev/null && \
    make -j$(nproc --all) > /dev/null && \
    make install > /dev/null

WORKDIR /
RUN rm -rf /tmp/cmake
