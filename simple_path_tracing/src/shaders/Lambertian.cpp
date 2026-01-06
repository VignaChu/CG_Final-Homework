#include "shaders/Lambertian.hpp"
#include "samplers/SamplerInstance.hpp"

#include "Onb.hpp"

namespace SimplePathTracer
{
    /**
     * Lambertian��ɫ�����캯��
     * @param material ���ʶ���
     * @param textures ����������
     */
    Lambertian::Lambertian(Material& material, vector<Texture>& textures)
        : Shader                (material, textures)
    {
        // ��ȡ���ʵ���������ɫ
        auto diffuseColor = material.getProperty<Property::Wrapper::RGBType>("diffuseColor");
        if (diffuseColor) albedo = (*diffuseColor).value;
        else albedo = {1, 1, 1};  // Ĭ�ϰ�ɫ
    }
    
    /**
     * Lambertianɢ�����
     * ʵ������������䣬���������з����Ͼ���ɢ��
     * @param ray �������
     * @param hitPoint �ཻ��
     * @param normal ������
     * @return ɢ����Ϣ
     */
    Scattered Lambertian::shade(const Ray& ray, const Vec3& hitPoint, const Vec3& normal) const {
        Vec3 origin = hitPoint;

        auto u2 = defaultSamplerInstance<UniformInSquare>().sample2d();
        float u1 = 0.5f * (u2.x + 1.0f);
        float u2v = 0.5f * (u2.y + 1.0f);

        float r = sqrtf(u1);
        float phi = 2.0f * PI * u2v;
        float x = r * cosf(phi);
        float y = r * sinf(phi);
        float z = sqrtf(std::max(0.0f, 1.0f - u1));

        Vec3 localDir{x, y, z};

        Onb onb{normal};
        Vec3 direction = glm::normalize(onb.local(localDir));

        float cosTheta = std::max(0.0f, glm::dot(normal, direction));
        float pdf = cosTheta / PI;

        auto attenuation = albedo / PI;

        return {
            Ray{origin, direction},
            attenuation,
            Vec3{0},
            pdf,
            false
        };
    }
}