#include "shaders/Glass.hpp"

#include "samplers/SamplerInstance.hpp"

#include "glm/glm.hpp"

#include <algorithm>
#include <cmath>

namespace SimplePathTracer
{
    static inline float to01(float v) { return 0.5f * (v + 1.0f); }

    static inline float schlick(float cosTheta, float etaI, float etaT) {
        float r0 = (etaI - etaT) / (etaI + etaT);
        r0 = r0 * r0;
        float m = 1.0f - std::clamp(cosTheta, 0.0f, 1.0f);
        return r0 + (1.0f - r0) * (m * m * m * m * m);
    }

    Glass::Glass(Material& material, vector<Texture>& textures)
        : Shader(material, textures)
    {
        if (auto i = material.getProperty<Property::Wrapper::FloatType>("ior")) {
            ior = std::max(1.0001f, i->value);
        }
        if (auto a = material.getProperty<Property::Wrapper::RGBType>("absorbed")) {
            transmittance = a->value;
        }
    }

    Scattered Glass::shade(const Ray& ray, const Vec3& hitPoint, const Vec3& normal) const {
        Vec3 origin = hitPoint;

        Vec3 unitDir = glm::normalize(ray.direction);
        bool frontFace = glm::dot(unitDir, normal) < 0.0f;
        Vec3 n = frontFace ? normal : -normal;

        float etaI = frontFace ? 1.0f : ior;
        float etaT = frontFace ? ior : 1.0f;
        float eta = etaI / etaT;

        float cosTheta = std::min(glm::dot(-unitDir, n), 1.0f);
        float sin2Theta = std::max(0.0f, 1.0f - cosTheta * cosTheta);

        bool cannotRefract = eta * eta * sin2Theta > 1.0f;
        float reflectProb = schlick(cosTheta, etaI, etaT);

        float u = to01(defaultSamplerInstance<UniformInSquare>().sample2d().x);

        Vec3 direction;
        Vec3 attenuation{1, 1, 1};

        if (cannotRefract || u < reflectProb) {
            direction = glm::reflect(unitDir, n);
            attenuation = Vec3{1, 1, 1};
        } else {
            direction = glm::refract(unitDir, n, eta);
            attenuation = transmittance;
        }

        direction = glm::normalize(direction);

        origin = hitPoint + direction * 1e-4f;
        Scattered s;
        s.ray = Ray{origin, direction};
        s.attenuation = attenuation;
        s.emitted = Vec3{0};
        s.pdf = 0.0f;
        s.isDelta = true;
        return s;
    }
}
