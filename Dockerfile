# Active SLAM in deformable environments (Mengya Xu et al., IROS 2022)
# Replication image: the upstream MATLAB EKF simulations run in GNU Octave 9.4
# (+ Octave Forge "statistics" for normrnd; a 3-line wrapToPi shim replaces the
# MATLAB Mapping Toolbox function). Headless: plotting uses the gnuplot toolkit
# with invisible figures, video recording (VideoWriter) is switched off.
#
# Build:   docker build --progress=plain -t osrr/mengyaxu__activeslam-in-deformable-environments:demo .
#
# Run the default headless demo (polygon + heart environments, predetermined path
# vs. local active planner, plus the global planner on the heart; N_STEPS steps each):
#          docker run --rm --cpus=3 --name osrr_aslam osrr/mengyaxu__activeslam-in-deformable-environments:demo
#   options:  -e N_STEPS=100            simulation steps per run (default 10; upstream 100 polygon / 200 heart;
#                                       the active planners take ~45-80 s per step in Octave)
#             -e ENVS="polygon"         only one environment (polygon | heart)
#             -e RUN_GLOBAL=0           skip the heart global/combined planner runs
#             -e SEED=1                 seed of the generated noise (getNoise.m)
#             -e OUT_DIR=/out -v $PWD/out:/out   keep results (.mat, .png, octave logs)
# No GPU needed.

FROM gnuoctave/octave:9.4.0

ENV DEBIAN_FRONTEND=noninteractive

# Octave Forge statistics package (normrnd), installed system-wide. The latest Forge
# release needs Octave >= 11, so pin 1.7.0 (supports Octave 9).
ARG STATISTICS_URL=https://github.com/gnu-octave/statistics/archive/refs/tags/release-1.7.0.tar.gz
RUN octave-cli --no-gui --eval "pkg install -global ${STATISTICS_URL}" \
    && octave-cli --no-gui --eval "pkg load statistics; disp(normrnd(0, 1))"

COPY . /opt/activeSLAM
RUN chmod +x /opt/activeSLAM/docker/run_demo.sh \
    && useradd -m -s /bin/bash demo

USER demo
WORKDIR /home/demo
CMD ["/opt/activeSLAM/docker/run_demo.sh"]
