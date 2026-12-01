# libadreno_utils (open source, Adreno 6xx)

Drop-in for Qualcomm's `libadreno_utils.so`, written for the A640 (sm8150). It exports what this tree's gralloc
(`gralloc/gr_adreno_info.cpp`), the vendor OpenCL runtime (`libCB`: `get_device_uuid`, `get_driver_uuid`,
`validate_resource_memory_layout_metadata`) and `libc2dcolorconvert` use: surface alignment, UBWC support,
pixel alignment, and the graphics metadata record (`adreno_init_memory_layout` and friends) that gralloc takes
buffer sizes from.

`au_tables.h` holds per-format facts (bpp, YUV/compressed, block sizes, UBWC support and block sizes) generated
from the vendor library's observed answers; the layout rules in `adreno_utils.c` are a re-implementation.

Verified on raphael (A640 v2) against the vendor library with the probes kept in the notes repo
(`tools/adreno-utils-oss`): 178,397 probe answers identical (all 80,400 metadata records byte-identical) and
identical `validate_resource_memory_layout_metadata` results; then run system-wide (gralloc, composer,
SurfaceFlinger, camera with OpenCL, Codec2 video, screenrecord) together with Mesa GL.

Limits: A640 v2 only (chip IDs/constants are fixed); the vendor GLES driver's imports
(`compute_fmt_minimal_aligned_width_and_height`, `validate_surface_metadata`) are not provided, so ship it
together with Mesa GL; 64-bit only so far.
