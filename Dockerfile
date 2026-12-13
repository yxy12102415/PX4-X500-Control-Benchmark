ARG BASE_IMAGE
FROM ${BASE_IMAGE}
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends ninja-build ccache libxml2-utils libunwind-dev libasio-dev libtinyxml2-dev libpoco-dev libgtest-dev genromfs zip xxd rsync
RUN python3 -m pip install --break-system-packages --no-cache-dir 'empy==3.3.4' kconfiglib pyros-genmsg jsonschema jinja2 packaging toml pyulog==1.1.0 pymavlink future cerberus sympy pyserial pycryptodome pkgconfig psutil lxml
