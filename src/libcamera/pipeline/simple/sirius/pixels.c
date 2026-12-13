// SPDX-License-Identifier: GPL-2.0-only
/* Offline Sirius capture. The caller owns all buffers. */
#include <stdint.h>

static inline int clamp10(int v)
{
	return v < 0 ? 0 : v > 1023 ? 1023 : v;
}

static inline int sample(const uint8_t *p, int site)
{
	return p[site] * 4 + ((p[4] >> (2 * site)) & 3);
}

/* Use the middle frame alone at motion boundaries. The other two frames
 * only contribute when their same-colour samples agree with the reference.
 */
static inline int temporal(int a, int b, int c, int limit)
{
	int da = a - b, dc = c - b;

	if (da < -limit || da > limit || dc < -limit || dc > limit)
		return b;
	return (a + b + c + 1) / 3;
}

/* Linearization tables are indexed by Bayer site, with 14-bit output.
 * Mesh gains include white balance and use Q10. Coordinates span the
 * full active window for both 1x and 2x2 modes.
 */
void correct_raw_rows(const uint8_t *a, const uint8_t *b, const uint8_t *c,
		 uint8_t *dst, int width, int height, int pitch,
		 const uint16_t *linear, const uint16_t *mesh, int limit,
		 const uint16_t *columns, int begin, int end)
{
	for (int y = begin; y < end; y++) {
		int row[2][17];
		int fy = y * (12 << 10) / (height - 1);
		int iy = fy >> 10;

		if (iy == 12)
			iy--;
		fy -= iy << 10;
		for (int j = 0; j < 2; j++) {
			const uint16_t *m = mesh + (2 * (y & 1) + j) * 221 + iy * 17;

			for (int i = 0; i < 17; i++)
				row[j][i] = (m[i] * (1024 - fy) + m[i + 17] * fy + 512) >> 10;
		}
		const uint16_t *table = linear + (y & 1) * 2048;
		for (int x = 0; x < width; x += 4) {
			int off = y * pitch + x / 4 * 5;
			int low = 0;

			for (int j = 0; j < 4; j++) {
				int fx = columns ? columns[x + j] : (x + j) * (16 << 10) / (width - 1);
				int ix = fx >> 10;
				int *r = row[j & 1];
				int v = temporal(sample(a + off, j), sample(b + off, j),
						 sample(c + off, j), limit);

				if (ix == 16)
					ix--;
				fx -= ix << 10;
				int scale = (r[ix] * (1024 - fx) + r[ix + 1] * fx + 512) >> 10;
				v = clamp10((table[1024 * (j & 1) + v] * scale + 8192) >> 14);
				dst[off + j] = v >> 2;
				low |= (v & 3) << (j * 2);
			}
			dst[off + 4] = low;
		}
	}
}

void correct_raw(const uint8_t *a, const uint8_t *b, const uint8_t *c,
		 uint8_t *dst, int width, int height, int pitch,
		 const uint16_t *linear, const uint16_t *mesh, int limit)
{
	correct_raw_rows(a, b, c, dst, width, height, pitch, linear, mesh, limit,
			 0, 0, height);
}

/* BPS has applied the CCM in linear RGB and emitted BT.601 full-range
 * P010. Apply the factory IPE transfer curve in RGB, preserving 4:2:0 UV.
 */
static inline void gamma_rows(const uint16_t *image, int width, int height,
			      const uint16_t *curve, uint16_t *p010, uint8_t *rgba,
			      int rotate, int begin, int end)
{
	int chroma = width * height + (begin / 2) * width;
	const uint16_t *uv = image + chroma;
	for (int y = begin; y < end; y += 2) {
		for (int x = 0; x < width; x += 2) {
			int u = (uv[0] >> 6) - 512, v = (uv[1] >> 6) - 512;
			int dr = (1436 * v + 512) >> 10;
			int dg = (512 - 352 * u - 731 * v) >> 10;
			int db = (1815 * u + 512) >> 10;
			int cb = 0, cr = 0;
			int ys[4];
			int base = y * width + x;

			for (int i = 0; i < 4; i++) {
				int luma = image[base + i / 2 * width + (i & 1)] >> 6;
				int r = curve[clamp10(luma + dr)];
				int g = curve[clamp10(luma + dg)];
				int b = curve[clamp10(luma + db)];

				ys[i] = (306 * r + 601 * g + 117 * b + 512) >> 10;
				cb += -173 * r - 339 * g + 512 * b;
				cr += 512 * r - 429 * g - 83 * b;
			}
			int u2 = clamp10(512 + ((cb + 2048) >> 12));
			int v2 = clamp10(512 + ((cr + 2048) >> 12));
			if (rgba) {
				/* Preserve the same quantisation and shared chroma as
				 * gamma_p010 + p010_to_rgb without a second frame pass. */
				dr = (1436 * (v2 - 512) + 512) >> 10;
				dg = (512 - 352 * (u2 - 512) - 731 * (v2 - 512)) >> 10;
				db = (1815 * (u2 - 512) + 512) >> 10;
				for (int i = 0; i < 4; i++) {
					int pos = base + i / 2 * width + (i & 1);
					if (rotate)
						pos = width * height - 1 - pos;
					uint8_t *pixel = rgba + 4 * pos;
					pixel[0] = clamp10(ys[i] + dr) >> 2;
					pixel[1] = clamp10(ys[i] + dg) >> 2;
					pixel[2] = clamp10(ys[i] + db) >> 2;
					pixel[3] = 255;
				}
			} else {
				for (int i = 0; i < 4; i++)
					p010[base + i / 2 * width + (i & 1)] = ys[i] << 6;
				p010[chroma] = u2 << 6;
				p010[chroma + 1] = v2 << 6;
			}
			chroma += 2;
			uv += 2;
		}
	}
}

void gamma_p010(uint16_t *image, int width, int height, const uint16_t *curve)
{
	gamma_rows(image, width, height, curve, image, 0, 0, 0, height);
}

/* Each range owns complete 2x2 blocks and writes to disjoint RGB rows. */
void photo_rgba_rows(const uint16_t *image, int width, int height, const uint16_t *curve,
		     uint8_t *out, int rotate, int begin, int end)
{
	gamma_rows(image, width, height, curve, 0, out, rotate, begin, end);
}

/* Centre crop to the requested aspect ratio, then sample the centre of
 * each output pixel. DRM ABGR/XBGR/BGR put red first on little endian.
 */
void p010_to_rgb(const uint16_t *src, int width, int height, uint8_t *out,
		 int w, int h, int stride, int bytes, int red_first, int rotate180)
{
	const uint16_t *uv = src + width * height;
	int cw = width, ch = height;
	if (w * height > h * width)
		ch = width * h / w;
	else
		cw = height * w / h;
	for (int y = 0; y < h; ++y) {
		int sy = (height - ch) / 2 + (2 * y + 1) * ch / (2 * h);
		if (rotate180)
			sy = height - 1 - sy;
		uint8_t *p = out + y * stride;
		for (int x = 0; x < w; ++x, p += bytes) {
			int sx = (width - cw) / 2 + (2 * x + 1) * cw / (2 * w);
			if (rotate180)
				sx = width - 1 - sx;
			int luma = src[sy * width + sx] >> 6;
			int pos = (sy / 2) * width + (sx & ~1);
			int u = (uv[pos] >> 6) - 512, v = (uv[pos + 1] >> 6) - 512;
			p[red_first ? 0 : 2] = clamp10(luma + ((1436 * v + 512) >> 10)) >> 2;
			p[1] = clamp10(luma + ((512 - 352 * u - 731 * v) >> 10)) >> 2;
			p[red_first ? 2 : 0] = clamp10(luma + ((1815 * u + 512) >> 10)) >> 2;
			if (bytes == 4)
				p[3] = 255;
		}
	}
}
