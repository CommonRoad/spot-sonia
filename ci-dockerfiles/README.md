# SPOT CI Dockerfiles
This directory contains the Dockerfiles used for GitLab CI. This README contains a quick tutorial on how to maintain and upgrade the current Dockerfiles to improve/change the CI pipelines.

Note that these Dockerfiles are currently not well optimized in regards to size and therefore build time. When optimizing the files, you can refer to [Docker Blog's official Intro Guide to Dockerfile Best Practices](https://blog.docker.com/2019/07/intro-guide-to-dockerfile-best-practices/).

One optimization that I can think of right now:
- `spotros` installs the entire `ros-melodic-jsk-rviz-plugins` package, which is more than 1GB in size, just to provide the required `tf` module. This can likely be retrieved in a more specific download.

## Dockerfiles overview
- **spotcmake**: used to build the standalone version of spot along with test and coverage.
- **spotros**: used to build the ros variant.

## Maintenance guide
Currently, all docker images are uploaded to my Dockerhub account (lukass1). If you want to make any changes to the Docker images, you will first have to edit the Dockerfile, then build and push the image to your Dockerhub account. Lastly, update the .gitlab-ci to fetch the Docker images from the new location on Dockerhub. A quick tutorial:

1. Create an account on [Dockerhub](https://hub.docker.com/)
2. Edit the Dockerfile
3. Build the Dockerfile using `docker build . --tag <username>/<imagename>` (username is your Dockerhub handle, imagename likely spotcmake or spotros)
4. Login to your docker account: `docker login`
5. Push the image to Dockerhub: `docker push <username>/<imagename>`
6. Change the image name in `.gitlab-ci` accordingly.
