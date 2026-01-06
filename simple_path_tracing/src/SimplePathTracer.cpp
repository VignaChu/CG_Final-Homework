#include "server/Server.hpp"

#include "scene/Scene.hpp"
#include "scene/Light.hpp"

#include "SimplePathTracer.hpp"

#include "VertexTransformer.hpp"
#include "intersections/intersections.hpp"

#include "samplers/SamplerInstance.hpp"

#include "samplers/UniformInSquare.hpp"

#include "glm/glm.hpp"
#include "glm/gtc/matrix_transform.hpp"

#include <atomic>
#include <algorithm>
#include <cmath>
#include <optional>
#include <numbers>

namespace SimplePathTracer
{
    namespace {
        // Diagnostics counters (reset each render)
        std::atomic<uint64_t> g_primaryRays{0};
        std::atomic<uint64_t> g_hitObject{0};
        std::atomic<uint64_t> g_hitTri{0};
        std::atomic<uint64_t> g_hitLight{0};

        // Scene units are large (~hundreds/thousands). Pure 1/r^2 makes point lights extremely dim.
        // Apply an exposure multiplier so a point light of intensity ~1 becomes visible.
        constexpr float kPointLightExposure = 200000.0f;

        inline float to01(float v) { return 0.5f * (v + 1.0f); }

        inline float max3(const Vec3& v) {
            return std::max(v.x, std::max(v.y, v.z));
        }

        inline float misPowerHeuristic(float pdfA, float pdfB) {
            float a2 = pdfA * pdfA;
            float b2 = pdfB * pdfB;
            return a2 / (a2 + b2);
        }

        inline float luminance(const Vec3& rgb) {
            // simple Rec.709 luminance
            return 0.2126f * rgb.x + 0.7152f * rgb.y + 0.0722f * rgb.z;
        }

        inline Vec3 cross3(const Vec3& a, const Vec3& b) {
            return Vec3{
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x
            };
        }

        inline float areaOf(const Vec3& u, const Vec3& v) {
            return glm::length(cross3(u, v));
        }

        inline float lightPowerWeight(const Vec3& u, const Vec3& v, const Vec3& radiance) {
            // proportional to flux: area * radiance
            return std::max(0.0f, areaOf(u, v)) * std::max(0.0f, luminance(radiance));
        }

        inline int sampleAreaLightByPower(const std::vector<NRenderer::AreaLight>& lights, float u01, float& outSelectPdf) {
            float sumW = 0.0f;
            for (const auto& l : lights) sumW += lightPowerWeight(l.u, l.v, l.radiance);

            // Fallback: uniform if all weights are zero
            if (sumW <= 1e-12f) {
                int n = (int)lights.size();
                int idx = std::min(n - 1, (int)(u01 * n));
                outSelectPdf = 1.0f / (float)n;
                return idx;
            }

            float target = u01 * sumW;
            float accum = 0.0f;
            for (int i = 0; i < (int)lights.size(); ++i) {
                float w = lightPowerWeight(lights[i].u, lights[i].v, lights[i].radiance);
                accum += w;
                if (target <= accum) {
                    outSelectPdf = w / sumW;
                    return i;
                }
            }

            // numeric fallback
            int last = (int)lights.size() - 1;
            float wLast = lightPowerWeight(lights[last].u, lights[last].v, lights[last].radiance);
            outSelectPdf = (sumW > 0.0f) ? (wLast / sumW) : (1.0f / (float)lights.size());
            return last;
        }
    }

    /**
     * GammaУ������
     * ����ɫ����ƽ����У����ģ�����۶����ȵĸ�֪
     * @param rgb ԭʼ��ɫ
     * @return У�������ɫ
     */
    RGB SimplePathTracerRenderer::gamma(const RGB& rgb) {
        return glm::sqrt(rgb);
    }

    /**
     * ��Ⱦ�����������̣߳�
     * ����ָ����Χ�ڵ������У�����·��׷�ټ���
     * @param pixels ���ػ�����
     * @param width ͼ�����
     * @param height ͼ��߶�
     * @param off ��ʼ��ƫ��
     * @param step �в��������ڶ��̷߳��䣩
     */
    void SimplePathTracerRenderer::renderTask(RGBA* pixels, int width, int height, int off, int step) {
        for(int i=off; i<height; i+=step) {  // ������������
            for (int j=0; j<width; j++) {    // ����ÿ�е�����
                Vec3 color{0, 0, 0};         // ��ʼ��������ɫ
                
                // ���ز��������
                for (int k=0; k < samples; k++) {
                    // Pixel sampling
                    // If samplesPerPixel is a perfect square, do stratified sampling in the pixel.
                    // Otherwise fallback to random jitter.
                    float rx = 0.0f;
                    float ry = 0.0f;
                    int n = (int)std::floor(std::sqrt((float)samples));
                    if (n * n == (int)samples && n > 0) {
                        int sx = k % n;
                        int sy = k / n;
                        auto u = defaultSamplerInstance<UniformInSquare>().sample2d();
                        float jx = to01(u.x);
                        float jy = to01(u.y);
                        rx = (sx + jx) / (float)n;
                        ry = (sy + jy) / (float)n;
                    } else {
                        auto r = defaultSamplerInstance<UniformInSquare>().sample2d();
                        rx = to01(r.x);
                        ry = to01(r.y);
                    }
                    float x = (float(j)+rx)/float(width);   // ��һ��x����
                    float y = (float(i)+ry)/float(height);  // ��һ��y����
                    
                    // ������������
                    auto ray = camera.shoot(x, y);
                    g_primaryRays.fetch_add(1, std::memory_order_relaxed);
                    color += trace(ray, 0, 0.0f);  // ·��׷��
                }
                color /= samples;  // ƽ���������
                color = gamma(color);  // GammaУ��
                pixels[(height-i-1)*width+j] = {color, 1};  // �洢���أ���תy���꣩
            }
        }
    }

    RGB SimplePathTracerRenderer::background(const Ray& ray) {
        if (scene.ambient.type == Ambient::Type::ENVIROMENT_MAP && scene.ambient.environmentMap.valid()) {
            auto texIdx = (size_t)scene.ambient.environmentMap;
            if (texIdx < scene.textures.size()) {
                const auto& tex = scene.textures[texIdx];
                if (tex.rgba && tex.width > 0 && tex.height > 0) {
                    Vec3 d = glm::normalize(ray.direction);

                    // lat-long mapping
                    float u = std::atan2(d.z, d.x) / (2.0f * (float)std::numbers::pi) + 0.5f;
                    float v = std::acos(std::clamp(d.y, -1.0f, 1.0f)) / (float)std::numbers::pi;

                    int x = (int)std::clamp(u * (tex.width - 1.0f), 0.0f, (float)(tex.width - 1));
                    int y = (int)std::clamp((1.0f - v) * (tex.height - 1.0f), 0.0f, (float)(tex.height - 1));

                    auto rgba = tex.rgba[y * tex.width + x];
                    return Vec3{rgba.r, rgba.g, rgba.b};
                }
            }
        }
        return scene.ambient.constant;
    }

    /**
     * ����Ⱦ����
     * ��ʼ����ɫ����ִ�ж��߳���Ⱦ��������Ⱦ���
     * @return ��Ⱦ������������ݡ����ȡ��߶ȣ�
     */
    auto SimplePathTracerRenderer::render() -> RenderResult {
        // reset diagnostics
        g_primaryRays.store(0);
        g_hitObject.store(0);
        g_hitTri.store(0);
        g_hitLight.store(0);

        // ��ʼ����ɫ������
        shaderPrograms.clear();
        ShaderCreator shaderCreator{};
        for (auto& m : scene.materials) {
            shaderPrograms.push_back(shaderCreator.create(m, scene.textures));
        }

        // �������ػ�����
        RGBA* pixels = new RGBA[width*height]{};

        // ���ֲ�����ת������������
        VertexTransformer vertexTransformer{};
        vertexTransformer.exec(spScene);

        // Build BVH after geometry is in world space.
        buildTriangleBVH();

        getServer().logger.log(
            "SimplePathTracer lights: point=" + std::to_string(scene.pointLightBuffer.size()) +
            ", area=" + std::to_string(scene.areaLightBuffer.size())
        );

        // ���߳���Ⱦ
        const auto taskNums = 8;  // ʹ��8���߳�
        thread t[taskNums];
        for (int i=0; i < taskNums; i++) {
            t[i] = thread(&SimplePathTracerRenderer::renderTask,
                this, pixels, width, height, i, taskNums);
        }
        for(int i=0; i < taskNums; i++) {
            t[i].join();  // �ȴ������߳����
        }

        getServer().logger.log(
            "SimplePathTracer stats: primary=" + std::to_string(g_primaryRays.load()) +
            ", hitObj=" + std::to_string(g_hitObject.load()) +
            ", hitTri=" + std::to_string(g_hitTri.load()) +
            ", hitLight=" + std::to_string(g_hitLight.load())
        );

        getServer().logger.log("Done...");
        return {pixels, width, height};
    }

    /**
     * �ͷ���Ⱦ����ڴ�
     * @param r ��Ⱦ���
     */
    void SimplePathTracerRenderer::release(const RenderResult& r) {
        auto [p, w, h] = r;
        delete[] p;  // �ͷ����ػ�����
    }

    /**
     * ���ҹ��������������ཻ
     * �������м����壬�ҵ�������ཻ��
     * @param r ����
     * @return ������ཻ��¼
     */
    HitRecord SimplePathTracerRenderer::closestHitObject(const Ray& r) {
        HitRecord closestHit = nullopt;
        float closest = FLOAT_INF;

        // �������
        for (auto& s : scene.sphereBuffer) {
            auto hitRecord = Intersection::xSphere(r, s, 0.000001, closest);
            if (hitRecord && hitRecord->t < closest) {
                closest = hitRecord->t;
                closestHit = hitRecord;
            }
        }

        // ��������� (ʹ��BVH)
        {
            auto hitRecord = closestHitTriangleBVH(r, 0.000001f, closest);
            if (hitRecord && hitRecord->t < closest) {
                closest = hitRecord->t;
                closestHit = hitRecord;
            }
        }

        // ���ƽ��
        for (auto& p : scene.planeBuffer) {
            auto hitRecord = Intersection::xPlane(r, p, 0.000001, closest);
            if (hitRecord && hitRecord->t < closest) {
                closest = hitRecord->t;
                closestHit = hitRecord;
            }
        }

        if (closestHit) {
            g_hitObject.fetch_add(1, std::memory_order_relaxed);
        }
        return closestHit; 
    }
    
    /**
     * ���ҹ����������Դ���ཻ
     * �������������Դ���ҵ�������ཻ��
     * @param r ����
     * @return �ཻ����ͷ���ǿ��
     */
    optional<SimplePathTracerRenderer::AreaLightHit> SimplePathTracerRenderer::closestHitLight(const Ray& r) {
        AreaLightHit out{};

        if (scene.areaLightBuffer.empty()) return nullopt;

        float closestT = FLOAT_INF;
        int closestIdx = -1;
        Vec3 radiance{0};

        for (int i = 0; i < (int)scene.areaLightBuffer.size(); ++i) {
            auto& a = scene.areaLightBuffer[i];
            auto hitRecord = Intersection::xAreaLight(r, a, 0.000001, closestT);
            if (hitRecord && hitRecord->t < closestT) {
                closestT = hitRecord->t;
                closestIdx = i;
                radiance = a.radiance;
            }
        }

        if (closestIdx < 0 || closestT == FLOAT_INF) return nullopt;

        g_hitLight.fetch_add(1, std::memory_order_relaxed);
        out.t = closestT;
        out.lightIndex = closestIdx;
        out.radiance = radiance;
        return out;
    }

    /**
     * ·��׷��������
     * ʵ�����ؿ���·��׷���㷨���ݹ���������ɫ
     * @param r ����
     * @param currDepth ��ǰ�ݹ����
     * @return ������ɫ
     */
    RGB SimplePathTracerRenderer::trace(const Ray& r, int currDepth, float prevBsdfPdf) {
        if (currDepth >= (int)depth) return Vec3{0};

        auto hitObject = closestHitObject(r);
        auto hitLight = closestHitLight(r);
        float tLight = hitLight ? hitLight->t : FLOAT_INF;

        if (hitObject && hitObject->t < tLight) {
            const auto& hp = hitObject->hitPoint;
            const auto& n = hitObject->normal;

            // Fetch diffuse albedo for Lambertian.
            Vec3 albedo{1, 1, 1};
            bool isGlass = false;
            if (hitObject->material.valid() && hitObject->material.index() < scene.materials.size()) {
                auto& mtl = scene.materials[hitObject->material.index()];
                auto diffuseColor = mtl.getProperty<Property::Wrapper::RGBType>("diffuseColor");
                if (diffuseColor) albedo = (*diffuseColor).value;
                // Scene files use "Material Glass 2" (type=2)
                isGlass = (mtl.type == 2);
            }

            RGB direct{0};
            // For delta materials (glass), we skip diffuse-style direct lighting.
            if (isGlass) {
                direct = Vec3{0};
            } else {
            if (!scene.pointLightBuffer.empty()) {
                for (auto& pl : scene.pointLightBuffer) {
                    Vec3 toL = pl.position - hp;
                    float dist2 = glm::dot(toL, toL);
                    if (dist2 < 1e-12f) continue;
                    float dist = std::sqrt(dist2);

                    Vec3 wi = toL / dist;
                    float cosTheta = glm::dot(n, wi);
                    if (cosTheta <= 0.0f) continue;

                    Ray shadowRay{ hp + n * 1e-4f, wi };
                    auto shadowHit = closestHitObject(shadowRay);
                    bool visible = (!shadowHit) || (shadowHit && shadowHit->t > dist - 1e-3f);
                    if (!visible) continue;

                    Vec3 f = albedo / PI;
                    direct += f * pl.intensity * (kPointLightExposure * cosTheta / dist2);
                }
            }

            // Directional lights (delta)
            if (!scene.directionalLightBuffer.empty()) {
                for (auto& dl : scene.directionalLightBuffer) {
                    Vec3 wi = glm::normalize(-dl.direction);
                    float cosTheta = glm::dot(n, wi);
                    if (cosTheta <= 0.0f) continue;

                    Ray shadowRay{ hp + n * 1e-4f, wi };
                    auto shadowHit = closestHitObject(shadowRay);
                    if (shadowHit) continue;

                    Vec3 f = albedo / PI;
                    direct += f * dl.irradiance * cosTheta;
                }
            }

            // Spot lights (delta)
            if (!scene.spotLightBuffer.empty()) {
                for (auto& sl : scene.spotLightBuffer) {
                    Vec3 toL = sl.position - hp;
                    float dist2 = glm::dot(toL, toL);
                    if (dist2 < 1e-12f) continue;
                    float dist = std::sqrt(dist2);
                    Vec3 wi = toL / dist;
                    float cosTheta = glm::dot(n, wi);
                    if (cosTheta <= 0.0f) continue;

                    // cone test (direction points outward from light)
                    Vec3 LtoP = -wi;
                    Vec3 spotDir = glm::normalize(sl.direction);
                    float cosAng = glm::dot(glm::normalize(LtoP), spotDir);
                    float cosHot = std::cos(sl.hotSpot);
                    float cosFall = std::cos(sl.fallout);
                    if (cosAng <= cosFall) continue;
                    float falloff = 1.0f;
                    if (cosAng < cosHot) {
                        float t = (cosAng - cosFall) / std::max(1e-6f, (cosHot - cosFall));
                        falloff = std::clamp(t, 0.0f, 1.0f);
                    }

                    Ray shadowRay{ hp + n * 1e-4f, wi };
                    auto shadowHit = closestHitObject(shadowRay);
                    bool visible = (!shadowHit) || (shadowHit && shadowHit->t > dist - 1e-3f);
                    if (!visible) continue;

                    Vec3 f = albedo / PI;
                    direct += f * sl.intensity * (kPointLightExposure * falloff * cosTheta / dist2);
                }
            }

            // Area lights (NEE + MIS)
            if (!scene.areaLightBuffer.empty()) {
                constexpr int kAreaLightSamples = 2;
                int nLights = (int)scene.areaLightBuffer.size();
                Vec3 directArea{0};

                for (int s = 0; s < kAreaLightSamples; ++s) {
                    auto u2 = defaultSamplerInstance<UniformInSquare>().sample2d();
                    float su = to01(u2.x);
                    float sv = to01(u2.y);

                    float pSelect = 0.0f;
                    float uLight = to01(defaultSamplerInstance<UniformInSquare>().sample2d().x);
                    int lightIdx = sampleAreaLightByPower(scene.areaLightBuffer, uLight, pSelect);
                    const auto& a = scene.areaLightBuffer[lightIdx];

                    Vec3 nL = glm::normalize(glm::cross(a.u, a.v));
                    float area = areaOf(a.u, a.v);
                    if (area <= 1e-12f) continue;

                    Vec3 xL = a.position + a.u * su + a.v * sv;
                    Vec3 toL = xL - hp;
                    float dist2 = glm::dot(toL, toL);
                    if (dist2 <= 1e-12f) continue;

                    float dist = std::sqrt(dist2);
                    Vec3 wi = toL / dist;
                    float cosTheta = glm::dot(n, wi);
                    if (cosTheta <= 0.0f) continue;

                    float cosLight = glm::dot(nL, -wi);
                    if (cosLight <= 0.0f) continue;

                    Ray shadowRay{ hp + n * 1e-4f, wi };
                    auto shadowHit = closestHitObject(shadowRay);
                    bool visible = (!shadowHit) || (shadowHit && shadowHit->t > dist - 1e-3f);
                    if (!visible) continue;

                    // light pdf includes picking one light uniformly
                    float pdfLight = (dist2 / (cosLight * area));
                    float pdfLightSel = pdfLight * std::max(1e-12f, pSelect);
                    float pdfBsdf = cosTheta / PI;
                    float wLight = misPowerHeuristic(pdfLightSel, pdfBsdf);

                    Vec3 f = albedo / PI;
                    directArea += (f * a.radiance * cosTheta) * (wLight / std::max(1e-12f, pdfLightSel));
                }

                direct += directArea / (float)kAreaLightSamples;
            }
            }

            auto mtlHandle = hitObject->material;
            auto scattered = shaderPrograms[mtlHandle.index()]->shade(r, hp, n);
            auto scatteredRay = scattered.ray;
            auto attenuation = scattered.attenuation;
            auto emitted = scattered.emitted;

            // Russian roulette after a few bounces (keeps unbiased, reduces long-path cost)
            float rrScale = 1.0f;
            if (currDepth >= 3) {
                float rrProb = scattered.isDelta ? 0.95f : std::clamp(max3(albedo), 0.05f, 0.95f);
                float u = to01(defaultSamplerInstance<UniformInSquare>().sample2d().x);
                if (u > rrProb) return emitted + direct;
                rrScale = 1.0f / rrProb;
            }

            auto next = trace(scatteredRay, currDepth+1, scattered.pdf);
            float cosTerm = scattered.isDelta ? 1.0f : std::max(0.0f, glm::dot(n, scatteredRay.direction));
            float pdf = scattered.isDelta ? 1.0f : scattered.pdf;
            if (!scattered.isDelta && pdf <= 0.0f) return emitted + direct;

            return emitted + direct + rrScale * (attenuation * next * cosTerm / pdf);
        }
        else if (hitLight) {
            // If this light was reached via BSDF sampling, apply MIS weight against light-sampling.
            const auto& a = scene.areaLightBuffer[hitLight->lightIndex];
            Vec3 nL = glm::normalize(glm::cross(a.u, a.v));
            float area = areaOf(a.u, a.v);

            if (prevBsdfPdf > 0.0f && area > 1e-12f) {
                // selection pdf must match NEE (power-based, with uniform fallback)
                float sumW = 0.0f;
                for (const auto& l : scene.areaLightBuffer) sumW += lightPowerWeight(l.u, l.v, l.radiance);
                float pSelect = 0.0f;
                if (sumW <= 1e-12f) {
                    pSelect = 1.0f / (float)std::max(1, (int)scene.areaLightBuffer.size());
                } else {
                    pSelect = std::max(1e-12f, lightPowerWeight(a.u, a.v, a.radiance) / sumW);
                }

                Vec3 pL = r.origin + hitLight->t * r.direction;
                Vec3 wi = glm::normalize(pL - r.origin);
                float dist2 = glm::dot(pL - r.origin, pL - r.origin);
                float cosLight = glm::dot(nL, -wi);
                if (cosLight > 0.0f) {
                    float pdfLight = (dist2 / (cosLight * area));
                    float pdfLightSel = pdfLight * pSelect;
                    float wBsdf = misPowerHeuristic(prevBsdfPdf, pdfLightSel);
                    return hitLight->radiance * wBsdf;
                }
            }
            return hitLight->radiance;
        }
        else {
            return background(r);
        }
    }

    // --- BVH implementation ---
    SimplePathTracerRenderer::AABB SimplePathTracerRenderer::triangleBounds(int triIndex) const {
        const auto& t = scene.triangleBuffer[triIndex];
        AABB b;
        b.expand(t.v1);
        b.expand(t.v2);
        b.expand(t.v3);
        return b;
    }

    bool SimplePathTracerRenderer::intersectAABB(const Ray& ray, const AABB& box, float tMin, float tMax) const {
        // Robust slab test (handles dir ~= 0)
        constexpr float EPS = 1e-8f;

        for (int axis = 0; axis < 3; ++axis) {
            float origin = axis == 0 ? ray.origin.x : (axis == 1 ? ray.origin.y : ray.origin.z);
            float dir = axis == 0 ? ray.direction.x : (axis == 1 ? ray.direction.y : ray.direction.z);
            float bmin = axis == 0 ? box.min.x : (axis == 1 ? box.min.y : box.min.z);
            float bmax = axis == 0 ? box.max.x : (axis == 1 ? box.max.y : box.max.z);

            // Ray parallel to slab: must be within the slab to have intersection.
            if (std::abs(dir) < EPS) {
                if (origin < bmin || origin > bmax) return false;
                continue;
            }

            float invD = 1.0f / dir;
            float t0 = (bmin - origin) * invD;
            float t1 = (bmax - origin) * invD;
            if (t0 > t1) std::swap(t0, t1);

            tMin = t0 > tMin ? t0 : tMin;
            tMax = t1 < tMax ? t1 : tMax;
            if (tMax < tMin) return false;
        }
        return true;
    }

    int SimplePathTracerRenderer::buildBVHRecursive(int start, int end) {
        BVHNode node;
        node.start = start;
        node.count = end - start;

        // Compute bounds
        AABB bounds;
        for (int i = start; i < end; ++i) {
            bounds.expand(triangleBounds(bvhTriIndices[i]));
        }
        node.box = bounds;

        const int leafThreshold = 4;
        const int currIndex = (int)bvhNodes.size();
        bvhNodes.push_back(node);

        if (node.count <= leafThreshold) {
            // Leaf
            return currIndex;
        }

        // Compute centroid bounds
        AABB centroidBounds;
        for (int i = start; i < end; ++i) {
            const auto& tri = scene.triangleBuffer[bvhTriIndices[i]];
            Vec3 c = (tri.v1 + tri.v2 + tri.v3) / 3.0f;
            centroidBounds.expand(c);
        }

        Vec3 extent = centroidBounds.max - centroidBounds.min;
        int axis = 0;
        if (extent.y > extent.x) axis = 1;
        if (extent.z > (axis == 0 ? extent.x : extent.y)) axis = 2;

        auto centroidCoord = [&](int triIdx) {
            const auto& tri = scene.triangleBuffer[triIdx];
            Vec3 c = (tri.v1 + tri.v2 + tri.v3) / 3.0f;
            return axis == 0 ? c.x : (axis == 1 ? c.y : c.z);
        };

        int mid = (start + end) / 2;
        std::nth_element(
            bvhTriIndices.begin() + start,
            bvhTriIndices.begin() + mid,
            bvhTriIndices.begin() + end,
            [&](int a, int b) { return centroidCoord(a) < centroidCoord(b); }
        );

        // Degenerate split safeguard
        if (mid == start || mid == end) {
            mid = start + (end - start) / 2;
        }

        int left = buildBVHRecursive(start, mid);
        int right = buildBVHRecursive(mid, end);

        bvhNodes[currIndex].left = left;
        bvhNodes[currIndex].right = right;
        bvhNodes[currIndex].count = 0; // mark as interior

        return currIndex;
    }

    void SimplePathTracerRenderer::buildTriangleBVH() {
        bvhTriIndices.clear();
        bvhNodes.clear();
        bvhBuilt = false;

        if (scene.triangleBuffer.empty()) {
            return;
        }

        bvhTriIndices.resize(scene.triangleBuffer.size());
        for (int i = 0; i < (int)bvhTriIndices.size(); ++i) bvhTriIndices[i] = i;

        bvhNodes.reserve((int)scene.triangleBuffer.size() * 2);
        buildBVHRecursive(0, (int)bvhTriIndices.size());
        bvhBuilt = true;
    }

    HitRecord SimplePathTracerRenderer::closestHitTriangleBVH(const Ray& ray, float tMin, float tMax) {
        if (!bvhBuilt || bvhNodes.empty()) return getMissRecord();

        HitRecord closestHit = getMissRecord();
        float closest = tMax;

        // iterative stack traversal
        std::vector<int> stack;
        stack.reserve(64);
        stack.push_back(0);

        while (!stack.empty()) {
            int nodeIdx = stack.back();
            stack.pop_back();
            const auto& node = bvhNodes[nodeIdx];

            if (!intersectAABB(ray, node.box, tMin, closest)) continue;

            if (node.isLeaf()) {
                for (int i = 0; i < node.count; ++i) {
                    int triIndex = bvhTriIndices[node.start + i];
                    const auto& tri = scene.triangleBuffer[triIndex];
                    auto hit = Intersection::xTriangle(ray, tri, tMin, closest);
                    if (hit && hit->t < closest) {
                        closest = hit->t;
                        closestHit = hit;
                    }
                }
            } else {
                // push children (order doesn't matter much; could be near-first)
                if (node.left >= 0) stack.push_back(node.left);
                if (node.right >= 0) stack.push_back(node.right);
            }
        }

        if (closestHit) {
            g_hitTri.fetch_add(1, std::memory_order_relaxed);
        }

        return closestHit;
    }
}