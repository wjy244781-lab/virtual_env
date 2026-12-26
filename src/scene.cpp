#include "parse.hpp"
#include <assimp/Importer.hpp>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <algorithm>
#include <numeric>
#include <set>

namespace ve {
namespace {
void box(Surface& obj, Vec size) {
    if (size.minCoeff() <= 0)
        throw std::invalid_argument("Box size must be positive");
    for (int i = 0; i < 8; ++i)
        obj.vertices.emplace_back((i & 1 ? .5 : -.5) * size.x(), (i & 2 ? .5 : -.5) * size.y(),
                                  (i & 4 ? .5 : -.5) * size.z());
    obj.faces = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4},
                 {2, 6, 7}, {2, 7, 3}, {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
}
void cylinder(Surface& obj, double r, double h) {
    if (!(r > 0 && h > 0 && std::isfinite(h + r)))
        throw std::invalid_argument("Invalid cylinder");
    constexpr unsigned n = 64;
    obj.vertices = {{0, 0, -h / 2}, {0, 0, h / 2}};
    for (unsigned i = 0; i < n; ++i) {
        double a = i * 360 * deg / n;
        for (double z : {-h / 2, h / 2})
            obj.vertices.emplace_back(r * std::cos(a), r * std::sin(a), z);
        unsigned j = 2 + i * 2, k = 2 + ((i + 1) % n) * 2;
        obj.faces.insert(obj.faces.end(),
                         {{0, k, j}, {1, j + 1, k + 1}, {j, k, k + 1}, {j, k + 1, j + 1}});
    }
}
void mesh(Surface& obj, const Path& file, Vec scale) {
    Assimp::Importer importer;
    const auto* scene = importer.ReadFile(
        file.string(), aiProcess_Triangulate | aiProcess_PreTransformVertices |
                           aiProcess_JoinIdenticalVertices | aiProcess_ValidateDataStructure);
    if (!scene)
        throw std::runtime_error(file.string() + ": " + importer.GetErrorString());
    for (unsigned m = 0; m < scene->mNumMeshes; ++m) {
        const auto& s = *scene->mMeshes[m];
        unsigned base = obj.vertices.size();
        for (unsigned i = 0; i < s.mNumVertices; ++i) {
            auto v = s.mVertices[i];
            obj.vertices.push_back(Vec(v.x, v.y, v.z).cwiseProduct(scale));
        }
        for (unsigned i = 0; i < s.mNumFaces; ++i) {
            const auto& f = s.mFaces[i];
            if (f.mNumIndices == 3)
                obj.faces.push_back({base + f.mIndices[0], base + f.mIndices[1], base + f.mIndices[2]});
        }
    }
}
using Bounds = Eigen::AlignedBox3d;
struct Triangle {
    Vec a, ab, ac;
    int id;
    Vec center() const { return a + (ab + ac) / 3.; }
};
struct Node {
    Bounds box;
    int left = -1, right = -1, begin = 0, end = 0;
};
// Slab test handles rays exactly parallel to a face without 0 * infinity.
inline double entry(const Bounds& b, const Vec& o, const Vec& inv, double limit) {
    double near = 0, far = limit;
    for (int i = 0; i < 3; ++i) {
        if (inv[i] == 0) {
            if (o[i] < b.min()[i] || o[i] > b.max()[i])
                return -1;
            continue;
        }
        double a = (b.min()[i] - o[i]) * inv[i], z = (b.max()[i] - o[i]) * inv[i];
        near = std::max(near, std::min(a, z));
        far = std::min(far, std::max(a, z));
    }
    return near <= far + 1e-10 ? near : -1;
}
} // namespace

struct Scene::Impl {
    std::vector<Surface> objects;
    std::vector<Triangle> tris;
    std::vector<Node> tree;
    int build(int begin, int end) {
        int idx = tree.size();
        tree.emplace_back();
        Bounds centers;
        for (int i = begin; i < end; ++i) {
            const auto& t = tris[i];
            tree[idx].box.extend(t.a);
            tree[idx].box.extend(t.a + t.ab);
            tree[idx].box.extend(t.a + t.ac);
            centers.extend(t.center());
        }
        tree[idx].box.min().array() -= 1e-9;
        tree[idx].box.max().array() += 1e-9;
        if (end - begin <= 4) {
            tree[idx].begin = begin;
            tree[idx].end = end;
            return idx;
        }
        Eigen::Index axis;
        centers.sizes().maxCoeff(&axis);
        int mid = (begin + end) / 2;
        std::nth_element(
            tris.begin() + begin, tris.begin() + mid, tris.begin() + end,
            [axis](const Triangle& a, const Triangle& b) { return a.center()[axis] < b.center()[axis]; });
        int l = build(begin, mid), r = build(mid, end);
        tree[idx].left = l;
        tree[idx].right = r;
        return idx;
    }
    void trace(int index, const Vec& o, const Vec& d, const Vec& inv, Hit& hit) const {
        const auto& n = tree[index];
        if (n.left >= 0) {
            int a = n.left, b = n.right;
            double da = entry(tree[a].box, o, inv, hit.range), db = entry(tree[b].box, o, inv, hit.range);
            if (da > db) {
                std::swap(a, b);
                std::swap(da, db);
            }
            if (da >= 0)
                trace(a, o, d, inv, hit);
            if (db >= 0 && db <= hit.range + 1e-10)
                trace(b, o, d, inv, hit);
            return;
        }
        for (int i = n.begin; i < n.end; ++i) {
            const auto& t = tris[i];
            Vec cross = d.cross(t.ac);
            double det = t.ab.dot(cross);
            if (std::abs(det) < 1e-13)
                continue;
            Vec s = o - t.a;
            double u = s.dot(cross) / det;
            if (u < -1e-10 || u > 1 + 1e-10)
                continue;
            Vec q = s.cross(t.ab);
            double v = d.dot(q) / det;
            if (v < -1e-10 || u + v > 1 + 1e-10)
                continue;
            double distance = t.ac.dot(q) / det;
            if (distance > 1e-7 && distance <= hit.range)
                hit = {distance, t.id};
        }
    }
};

Scene::Scene(const Path& file) {
    auto data = std::make_shared<Impl>();
    auto objects = YAML::LoadFile(file.string())["objects"];
    if (!objects.IsSequence())
        throw std::invalid_argument("Expected objects list in " + file.string());
    std::set<std::string> names;
    for (const auto& item : objects) {
        Surface obj;
        obj.name = item["name"].as<std::string>();
        if (!names.insert(obj.name).second)
            throw std::invalid_argument("Duplicate object " + obj.name);
        obj.color = parse::vec(item["color"], {.52, .63, .74});
        obj.reflectivity = item["reflectivity"].as<float>(.5f);
        if (obj.color.maxCoeff() > 1 || obj.color.minCoeff() < 0 ||
            !(obj.reflectivity >= 0 && obj.reflectivity <= 1))
            throw std::invalid_argument("Invalid color/reflectivity: " + obj.name);
        auto type = item["type"].as<std::string>();
        if (type == "box")
            box(obj, parse::vec(item["size"]));
        else if (type == "cylinder")
            cylinder(obj, item["radius"].as<double>(), item["height"].as<double>());
        else if (type == "mesh")
            mesh(obj, file.parent_path() / item["file"].as<std::string>(),
                 parse::vec(item["scale"], Vec::Ones()));
        else
            throw std::invalid_argument("Unknown shape: " + type);
        Pose pose = parse::pose(item);
        for (auto& v : obj.vertices) {
            v = pose.point(v);
            if (!v.allFinite())
                throw std::invalid_argument("Bad vertex in " + obj.name);
        }
        int id = data->objects.size();
        auto count = data->tris.size();
        for (auto [a, b, c] : obj.faces) {
            const auto& v = obj.vertices;
            Triangle t{v[a], v[b] - v[a], v[c] - v[a], id};
            if (t.ab.cross(t.ac).squaredNorm() > 1e-26)
                data->tris.push_back(t);
        }
        if (data->tris.size() == count)
            throw std::invalid_argument("No valid triangles in " + obj.name);
        data->objects.push_back(std::move(obj));
    }
    if (data->tris.empty())
        throw std::invalid_argument("Empty scene");
    data->build(0, data->tris.size());
    data_ = std::move(data);
}
const std::vector<Surface>& Scene::surfaces() const {
    return data_->objects;
}
Vec Scene::lower() const {
    return data_->tree.front().box.min();
}
Vec Scene::upper() const {
    return data_->tree.front().box.max();
}
Hit Scene::cast(const Vec& o, const Vec& d, double limit) const {
    Hit hit{limit, -1};
    Vec inv;
    for (int i = 0; i < 3; ++i)
        inv[i] = std::abs(d[i]) < 1e-15 ? 0 : 1. / d[i];
    if (entry(data_->tree.front().box, o, inv, limit) >= 0)
        data_->trace(0, o, d, inv, hit);
    return hit;
}
} // namespace ve
