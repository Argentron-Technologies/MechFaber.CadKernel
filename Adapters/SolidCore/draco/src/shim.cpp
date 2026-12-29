// C shim over Google's Draco 1.5.7: encode a triangle mesh (positions, optional normals) the way glTF's
// KHR_draco_mesh_compression stores it, and decode one back. No C++ type or exception crosses it.

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>

#include "draco/compression/decode.h"
#include "draco/compression/encode.h"
#include "draco/mesh/mesh.h"

namespace {

void set_error(char* err, size_t len, const std::string& msg) {
  if (err == nullptr || len == 0) return;
  std::strncpy(err, msg.c_str(), len - 1);
  err[len - 1] = '\0';
}

template <typename T>
T* copy_out(const T* src, size_t n) {
  T* p = static_cast<T*>(std::malloc(n * sizeof(T) + 1));
  if (p != nullptr && n > 0) std::memcpy(p, src, n * sizeof(T));
  return p;
}

int add_float_attribute(draco::Mesh& mesh, draco::GeometryAttribute::Type type, const float* data,
                        uint32_t num_points) {
  draco::GeometryAttribute ga;
  ga.Init(type, nullptr, 3, draco::DT_FLOAT32, false, sizeof(float) * 3, 0);
  const int id = mesh.AddAttribute(ga, true, num_points);
  draco::PointAttribute* att = mesh.attribute(id);
  for (uint32_t i = 0; i < num_points; ++i) {
    att->SetAttributeValue(draco::AttributeValueIndex(i), data + 3 * static_cast<size_t>(i));
  }
  return id;
}

}  // namespace

extern "C" {

// Encodes a mesh. speed: Draco's speed setting 0..10 (0 = smallest and slowest), as OCCT's
// compression_level. q_*: quantization bits (0 = no quantization for that attribute). On success
// writes the buffer (free with scd_free), the encoded point and face counts (the glTF accessor
// counts) and the attributes' unique ids (normal_id -1 when no normals were given). Returns 0 on
// success, else 1 with a message in err.
int scd_encode(const float* positions, uint32_t num_points, const float* normals, const uint32_t* indices,
               uint32_t num_triangles, int32_t speed, int32_t q_position, int32_t q_normal, uint8_t** out,
               size_t* out_len, uint32_t* encoded_points, uint32_t* encoded_faces, int32_t* position_id,
               int32_t* normal_id, char* err, size_t err_len) {
  try {
    if (positions == nullptr || indices == nullptr || num_points == 0 || num_triangles == 0) {
      set_error(err, err_len, "draco encode: empty mesh");
      return 1;
    }
    draco::Mesh mesh;
    mesh.set_num_points(num_points);
    const int pos = add_float_attribute(mesh, draco::GeometryAttribute::POSITION, positions, num_points);
    int nrm = -1;
    if (normals != nullptr) {
      nrm = add_float_attribute(mesh, draco::GeometryAttribute::NORMAL, normals, num_points);
    }
    mesh.SetNumFaces(num_triangles);
    for (uint32_t f = 0; f < num_triangles; ++f) {
      draco::Mesh::Face face;
      for (int c = 0; c < 3; ++c) {
        const uint32_t v = indices[3 * static_cast<size_t>(f) + c];
        if (v >= num_points) {
          set_error(err, err_len, "draco encode: a triangle index is out of range");
          return 1;
        }
        face[c] = draco::PointIndex(v);
      }
      mesh.SetFace(draco::FaceIndex(f), face);
    }

    draco::Encoder encoder;
    encoder.SetTrackEncodedProperties(true);  // the encoded point/face counts glTF's accessors need
    const int s = speed < 0 ? 0 : (speed > 10 ? 10 : speed);
    encoder.SetSpeedOptions(s, s);
    if (q_position > 0) encoder.SetAttributeQuantization(draco::GeometryAttribute::POSITION, q_position);
    if (nrm >= 0 && q_normal > 0) encoder.SetAttributeQuantization(draco::GeometryAttribute::NORMAL, q_normal);
    encoder.SetEncodingMethod(draco::MESH_EDGEBREAKER_ENCODING);

    draco::EncoderBuffer buffer;
    const draco::Status status = encoder.EncodeMeshToBuffer(mesh, &buffer);
    if (!status.ok()) {
      set_error(err, err_len, std::string("draco encode: ") + status.error_msg_string());
      return 1;
    }
    *out = copy_out(reinterpret_cast<const uint8_t*>(buffer.data()), buffer.size());
    *out_len = buffer.size();
    *encoded_points = static_cast<uint32_t>(encoder.num_encoded_points());
    *encoded_faces = static_cast<uint32_t>(encoder.num_encoded_faces());
    *position_id = static_cast<int32_t>(mesh.attribute(pos)->unique_id());
    *normal_id = nrm >= 0 ? static_cast<int32_t>(mesh.attribute(nrm)->unique_id()) : -1;
    return 0;
  } catch (const std::exception& e) {
    set_error(err, err_len, std::string("draco encode: ") + e.what());
    return 1;
  } catch (...) {
    set_error(err, err_len, "draco encode: unknown failure");
    return 1;
  }
}

// Decodes a Draco mesh. position_id / normal_id: the attributes' unique ids as glTF's extension
// names them, or -1 to take the mesh's POSITION / NORMAL attribute. Positions and normals come
// out as 3 floats per point (normals null when the mesh has none), indices 3 per triangle; free
// each with scd_free.
int scd_decode(const uint8_t* data, size_t len, int32_t position_id, int32_t normal_id, float** positions,
               float** normals, uint32_t* num_points, uint32_t** indices, uint32_t* num_triangles, char* err,
               size_t err_len) {
  try {
    draco::DecoderBuffer buffer;
    buffer.Init(reinterpret_cast<const char*>(data), len);
    draco::Decoder decoder;
    auto result = decoder.DecodeMeshFromBuffer(&buffer);
    if (!result.ok()) {
      set_error(err, err_len, std::string("draco decode: ") + result.status().error_msg_string());
      return 1;
    }
    std::unique_ptr<draco::Mesh> mesh = std::move(result).value();
    const draco::PointAttribute* pos = position_id >= 0 ? mesh->GetAttributeByUniqueId(position_id)
                                                        : mesh->GetNamedAttribute(draco::GeometryAttribute::POSITION);
    if (pos == nullptr) {
      set_error(err, err_len, "draco decode: the mesh has no position attribute");
      return 1;
    }
    const draco::PointAttribute* nrm = normal_id >= 0 ? mesh->GetAttributeByUniqueId(normal_id)
                                                      : mesh->GetNamedAttribute(draco::GeometryAttribute::NORMAL);
    const uint32_t n = mesh->num_points();
    float* p = static_cast<float*>(std::malloc(sizeof(float) * 3 * n + 1));
    float* q = nrm != nullptr ? static_cast<float*>(std::malloc(sizeof(float) * 3 * n + 1)) : nullptr;
    for (uint32_t i = 0; i < n; ++i) {
      const draco::PointIndex pi(i);
      pos->ConvertValue<float, 3>(pos->mapped_index(pi), p + 3 * static_cast<size_t>(i));
      if (q != nullptr) nrm->ConvertValue<float, 3>(nrm->mapped_index(pi), q + 3 * static_cast<size_t>(i));
    }
    const uint32_t nf = mesh->num_faces();
    uint32_t* idx = static_cast<uint32_t*>(std::malloc(sizeof(uint32_t) * 3 * nf + 1));
    for (uint32_t f = 0; f < nf; ++f) {
      const draco::Mesh::Face& face = mesh->face(draco::FaceIndex(f));
      for (int c = 0; c < 3; ++c) idx[3 * static_cast<size_t>(f) + c] = face[c].value();
    }
    *positions = p;
    *normals = q;
    *num_points = n;
    *indices = idx;
    *num_triangles = nf;
    return 0;
  } catch (const std::exception& e) {
    set_error(err, err_len, std::string("draco decode: ") + e.what());
    return 1;
  } catch (...) {
    set_error(err, err_len, "draco decode: unknown failure");
    return 1;
  }
}

void scd_free(void* p) { std::free(p); }

}  // extern "C"
