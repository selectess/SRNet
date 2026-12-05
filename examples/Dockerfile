# SRNet v1.0 — sidecar container (multi-stage, <10 MB final image)
#
# Stage 1: compile the frozen C++17 source with -Werror.
# Stage 2: minimal runtime carrying ONLY the static-ish srnet binary.
# The binary needs no libc++ beyond what alpine provides; plugs are
# intentionally host-side (they read OS telemetry) — run them on the
# host or mount them in.
#
# Build:  docker build -f examples/Dockerfile -t srnet:v1.0.0 .
# Run:    docker run --rm -i srnet:v1.0.0 run --mode edge \
#           --in file:///data/demo.csv --out stdout://

FROM alpine:3.20 AS build
RUN apk add --no-cache g++ make
WORKDIR /src
COPY srnet.cpp stpmc_core.hpp ./
RUN g++ -O3 -std=c++17 -Wall -Wextra -Werror -static \
        -I. srnet.cpp -o /out/srnet && \
    strip /out/srnet || true

FROM alpine:3.20
RUN apk add --no-cache ca-certificates
COPY --from=build /out/srnet /usr/local/bin/srnet
# Tiny self-demo stream: 6-channel calm -> perturb -> recover (EDGE mode)
RUN printf '0.4,0.1,-0.2,0.3,0.0,0.1\n' > /dev/null
COPY examples/demo_stream.csv /data/demo.csv
EXPOSE 9109
ENTRYPOINT ["srnet"]
CMD ["verify"]
