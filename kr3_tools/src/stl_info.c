/*
 * stl_info - bounding box and triangle count of binary STL files (C11, no dependencies).
 *
 *   stl_info file.stl [file2.stl ...]
 *   -> <file> triangles=<n> min=(x y z) max=(x y z) size=(dx dy dz)
 *
 * Used to check robot/gripper meshes before they enter the URDF: units (metres vs mm),
 * origin placement and triangle budget (< ~20k per visual link for RViz/Gazebo).
 * Exit code: 0 ok, 1 usage, 2 unreadable or malformed file.
 */
#include <float.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
  uint32_t triangles;
  float min[3];
  float max[3];
} stl_stats;

static int read_u32le(FILE * f, uint32_t * out)
{
  unsigned char b[4];
  if (fread(b, 1, 4, f) != 4) return -1;
  *out = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
  return 0;
}

static int read_f32le(const unsigned char * b, float * out)
{
  uint32_t u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
  memcpy(out, &u, sizeof(float));
  return 0;
}

/* Returns 0 on success. Rejects ASCII STL and files whose size does not match the header. */
static int stl_scan(const char * path, stl_stats * s)
{
  FILE * f = fopen(path, "rb");
  if (!f) return -1;
  unsigned char header[80];
  if (fread(header, 1, 80, f) != 80 || read_u32le(f, &s->triangles) != 0) {
    fclose(f);
    return -2;
  }
  if (fseek(f, 0, SEEK_END) != 0) {
    fclose(f);
    return -2;
  }
  long size = ftell(f);
  if (size != 84L + 50L * (long)s->triangles) { /* ASCII STL or truncated */
    fclose(f);
    return -3;
  }
  fseek(f, 84, SEEK_SET);
  for (int k = 0; k < 3; ++k) {
    s->min[k] = FLT_MAX;
    s->max[k] = -FLT_MAX;
  }
  unsigned char tri[50];
  for (uint32_t i = 0; i < s->triangles; ++i) {
    if (fread(tri, 1, 50, f) != 50) {
      fclose(f);
      return -2;
    }
    for (size_t v = 0; v < 3; ++v) {       /* skip the 12-byte normal */
      for (size_t k = 0; k < 3; ++k) {
        float x;
        read_f32le(tri + 12 + 12 * v + 4 * k, &x);
        if (x < s->min[k]) s->min[k] = x;
        if (x > s->max[k]) s->max[k] = x;
      }
    }
  }
  fclose(f);
  return 0;
}

int main(int argc, char ** argv)
{
  if (argc < 2) {
    fprintf(stderr, "usage: %s file.stl [file.stl ...]\n", argv[0]);
    return 1;
  }
  int rc = 0;
  for (int i = 1; i < argc; ++i) {
    stl_stats s;
    int r = stl_scan(argv[i], &s);
    if (r != 0) {
      fprintf(stderr, "%s: %s\n", argv[i],
              r == -1 ? "cannot open" : r == -3 ? "not a binary STL (or truncated)" : "malformed");
      rc = 2;
      continue;
    }
    printf("%s triangles=%u min=(%.4f %.4f %.4f) max=(%.4f %.4f %.4f) size=(%.4f %.4f %.4f)\n", argv[i],
           s.triangles, s.min[0], s.min[1], s.min[2], s.max[0], s.max[1], s.max[2],
           s.max[0] - s.min[0], s.max[1] - s.min[1], s.max[2] - s.min[2]);
  }
  return rc;
}
