#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <opencv2/opencv.hpp>
#include <type_traits>

#include <iostream>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include <limits>
#include <random>
#include <filesystem>
#include <map>

namespace fs = std::filesystem;

struct virtualCenter {
  float x;
  float y;
  float z;
};


template<class T>
class ProjectionTools {
public:

typedef typename pcl::PointCloud<T> PointCloud;
typedef typename pcl::PointCloud<T>::Ptr PointCloudPtr;

    ProjectionTools()
    {
        cloud = PointCloudPtr(new PointCloud);
    }

    void getPoint(const std::string path, const std::string cloudName)
    {
        if (pcl::io::loadPCDFile<T>(path + "/" + cloudName, *cloud) == -1)
        {
            std::cerr << "Error: Could not read PCD file!" << std::endl;
        } 
    }

//Перевод point Cloud в rangeПроекцию
    void convertToRange(const std::string path, const int img_h,
                                const int img_w, virtualCenter center_coorditan,
                                const std::string cloudName = "cloud.pcd");

//Переводим point Cloud в rangeПроекцию рекурсивно по папкам
    void recConvertToRange(const std::string path, const int img_h,
                           const int img_w, virtualCenter center_coorditan);

//Создание Карты глубины для PointCloud
    void createDepthMapCircle(const std::string path, const std::string cloudName = "cloud.pcd",
                                float per_min = 0.01, float per_max = 0.99,
                                const std::string outName = "Circle_depth_output.pcd");

//Перевод в проекцию вида сверху(Bird Eye View)
    void convertToBEV(const std::string path, std::pair<int,int>x_range,
                                std::pair<int,int>y_range, std::pair<int,int>z_range,
                                float cell_size = 0.2,
                                const std::string cloudName = "cloud.pcd",
                                const std::string outNameCloud = "BEV.pcd",
                                const std::string outNamePng = "image.jpg");

//Перевод в rangeПроекцию улучшения, генерирует облако и картинку на выходе
//Так же генерируем 5 фичей, можно будет использовать для нейронки
//TODO: Фичи не сохраняются, придумать куда и как их использовать
    void convertToRV2(const std::string path,
                            const int h , const int w,
                            const double vertical_angle_up,
                            const double vertical_angle_down,
                            const std::string cloudName = "cloud.pcd",
                            const std::string outName = "RV.pcd");

//Семплирование point Cloud
    void FurthestPointSampling(const std::string path,
                                    const int sampleCount,
                                    const std::string cloudName = "cloud.pcd",
                                    const std::string outName = "RV.pcd");

//Генерация voxel point Cloud
    void VoxelEncode(const std::string path, std::pair<int,int>x_range,
                                    std::pair<int,int>y_range, std::pair<int,int>z_range,
                                    std::vector<double>voxel_size,
                                    int max_point = 3,
                                    const std::string cloudName = "cloud.pcd",
                                    const std::string outNameCloud = "Voxel.pcd" );

private:
    PointCloudPtr cloud;
};

    template<class T>
    void
    ProjectionTools<T>::recConvertToRange(const std::string path, const int img_h,
                             const int img_w, virtualCenter center_coorditan)
    {
        for(const auto& entry : fs::directory_iterator(path))
            if (entry.is_directory())
            {
                 convertToRange(entry.path().string(),img_h, img_w, center_coorditan);
            }
    }

    template<class T>
    void
    ProjectionTools<T>::createDepthMapCircle(const std::string path, const std::string cloudName,
                             float per_min, float per_max, const std::string outName)
    {
        getPoint(path, cloudName);

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr depth_cloud(new pcl::PointCloud<pcl::PointXYZRGB>);
        depth_cloud->width = cloud->width;
        depth_cloud->height = cloud->height;
        depth_cloud->reserve(cloud->size()); 

        std::vector<float> depths;
        for (const auto& point : cloud->points) {
            float depth = sqrt(point.x*point.x + point.y*point.y + point.z*point.z);
            depths.push_back(depth);
        }

        std::sort(depths.begin(), depths.end());

        size_t n = depths.size();
        float min_depth_quantile = depths[static_cast<size_t>(per_min * n)];
        float max_depth_quantile = depths[static_cast<size_t>(per_max * n)];

        float depth_range_quantile = max_depth_quantile - min_depth_quantile;
        if (depth_range_quantile == 0) depth_range_quantile = 1.0f;

        auto depthToRGB = [](float depth_norm) -> std::tuple<uint8_t, uint8_t, uint8_t> {
            uint8_t r = 0;
            uint8_t g = static_cast<uint8_t>(depth_norm * 255);;
            uint8_t b = static_cast<uint8_t>((1.0f - depth_norm) * 255);
            return std::make_tuple(r, g, b);
        };

        for (const auto& point : cloud->points)
        {
            pcl::PointXYZRGB new_point;

            new_point.x = point.x;
            new_point.y = point.y;
            new_point.z = point.z;

            float depth = sqrt(point.x*point.x + point.y*point.y + point.z*point.z);

            float depth_norm = (depth - min_depth_quantile) / depth_range_quantile;
            depth_norm = std::clamp(depth_norm, 0.0f, 1.0f);           

            auto [r, g, b] = depthToRGB(depth_norm);

            new_point.r = r;
            new_point.g = g;
            new_point.b = b;

            depth_cloud->push_back(new_point);
        }

        pcl::io::savePCDFileASCII(path + "/" + outName, *depth_cloud);
        std::cout << "Depth Map Circle saved to " << path << "/" << outName << std::endl;  
    }

    template<class T>
    void
    ProjectionTools<T>::convertToRange(const std::string path, const int img_h,
                                const int img_w, virtualCenter center_coorditan,
                                const std::string cloudName)
    {
        ProjectionTools<T>::getPoint(path, cloudName);

        typename ProjectionTools<T>::PointCloudPtr range_cloud(new typename ProjectionTools<T>::PointCloud);
        range_cloud->reserve(ProjectionTools<T>::cloud->size()); 
        
        int resolution_x = img_h;
        int resolution_y = img_w;

        for (const auto& point : *ProjectionTools<T>::cloud)
        {
            if (point.x == 0 && point.y == 0 && point.z == 0 )continue;

            float theta = std::atan2(point.y - center_coorditan.y, point.x - center_coorditan.x);

            const double norm_squared = point.x*point.x + point.y*point.y + point.z*point.z;
            const double norm = std::sqrt(norm_squared);

            float phi = std::acos((point.z - center_coorditan.z) / norm);

            T new_point;

            new_point.x = std::floor((theta + M_PI) / (2 * M_PI) * resolution_x );
            new_point.y = std::floor(phi / M_PI * resolution_y );

            if constexpr (std::is_same_v<T, pcl::PointXYZRGB>) {
                new_point.r = point.r;
                new_point.g = point.g;
                new_point.b = point.b;
            }
            else if constexpr (std::is_same_v<T, pcl::PointXYZI>) {
                new_point.intensity = point.intensity;
            }

            range_cloud->push_back(new_point);
        }

        pcl::io::savePCDFileASCII(path + "/" + "output.pcd", *range_cloud);
        std::cout << "Convert To Range saved to " << path << "/output.pcd" << std::endl;  
    }


    template<class T>
    void 
    ProjectionTools<T>::convertToBEV(const std::string path, std::pair<int,int>x_range,
                                    std::pair<int,int>y_range, std::pair<int,int>z_range,
                                    float cell_size,
                                    const std::string cloudName,
                                    const std::string outNameCloud,
                                    const std::string outNamePng)
    {
        getPoint(path, cloudName);

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_fit(new pcl::PointCloud<pcl::PointXYZI>);
        
//Фильтруем данные
        for (const auto& point : cloud->points)
        {
            if  ((point.x >= x_range.first && point.x <= x_range.second) &&
                (point.y >= y_range.first && point.y <= y_range.second) &&
                (point.z >= z_range.first && point.z <= z_range.second))
                    cloud_fit->push_back(point);
        }


        for (auto& point : cloud_fit->points)
        {
            point.x = static_cast<int>(std::floor((x_range.second - point.x) / cell_size));
            point.y = static_cast<int>(std::floor((y_range.second - point.y) / cell_size));
            point.z -= z_range.first;
        }

//создание слоев и заполнение данных
        int height = static_cast<int>((x_range.second - x_range.first + 0.5) / cell_size);
        int width =  static_cast<int>((y_range.second - y_range.first + 0.5) / cell_size);

        std::cout << "height : " << height << " || width : " << width << std::endl;

        std::vector<std::vector<double>> intensity_map(height, std::vector<double>(width, 0.0));
        std::vector<std::vector<double>> height_map   (height, std::vector<double>(width, 0.0));
        std::vector<std::vector<double>> density_map  (height, std::vector<double>(width, 0.0));

        for (const auto& point : cloud_fit->points)
        {
            int bev_x = point.x; 
            int bev_y = point.y;
            double bev_z = point.z;
            int i_point = point.intensity;
            
            intensity_map[bev_x][bev_y] += i_point;
            height_map[bev_x][bev_y] = std::max(height_map[bev_x][bev_y], bev_z);
            density_map[bev_x][bev_y] += 1.0;
        }

        auto divide_with_condition =  [height, width](std::vector<std::vector<double>>& arr1,
                                         std::vector<std::vector<double>>& arr2)
            {
                std::vector<std::vector<double>> output_arr(height, std::vector<double>(width, 0.0));

                for (uint i = 0; i < arr1.size(); ++i)
                    for(uint j = 0; j < arr1[i].size(); ++j)
                    {
                        if (arr2[i][j] != 0.0)
                            output_arr[i][j] =  arr1[i][j] / arr2[i][j];
                        else
                            output_arr[i][j] = 0.0;
                    }

                return output_arr;
            };


//Нормализация данных
        intensity_map = divide_with_condition(intensity_map, density_map);
        int max_val = intensity_map[0][0];

        for (uint i = 0 ; i < height ; ++i)
            for (uint j = 0; j < width; ++j)
                max_val = std::max(max_val, static_cast<int>(intensity_map[i][j]));        

        auto normalize = [&max_val](std::vector<std::vector<double>>& arr)
        {
            std::cout << "max_val --> " << max_val << std::endl;
            for (const auto& row : arr) {
                auto row_max_it = std::max_element(row.begin(), row.end());
                if (row_max_it != row.end() && *row_max_it > max_val) {
                    max_val = *row_max_it;
                }
            }  

            for (uint i = 0; i < arr.size(); ++i)
                for (uint j = 0; j < arr[i].size(); ++j)
                    arr[i][j] /= max_val;
        };

        normalize(intensity_map);
        
        max_val = height_map[0][0];

        for (uint i = 0 ; i < height ; ++i)
            for (uint j = 0; j < width; ++j)
                max_val = std::max(max_val, static_cast<int>(height_map[i][j]));

        normalize(height_map);

        max_val = density_map[0][0];

        for (uint i = 0 ; i < height ; ++i)
            for (uint j = 0; j < width; ++j)
                max_val = std::max(max_val, static_cast<int>(density_map[i][j]));

        normalize(density_map);


//Фигарем 3 канальное изображение
        cv::Mat bev_map(height, width, CV_64FC3);

    // Заполняем поэлементно, используя ptr
        for (int i = 0; i < height; ++i) {
            cv::Vec3d* ptr = bev_map.ptr<cv::Vec3d>(i);
            for (int j = 0; j < width; ++j) {
                ptr[j][0] = intensity_map[i][j];
                ptr[j][1] = height_map[i][j];
                ptr[j][2] = density_map[i][j];
            }
        }

        pcl::io::savePCDFileASCII(outNameCloud, *cloud_fit);

        cv::Mat bev_img;
        bev_map.convertTo(bev_img, CV_8UC3, 255.0);
        cv::imwrite(outNamePng, bev_img);
        // cv::imshow("Density Map Float as Image", bev_img);
        // cv::waitKey(0);
    }



    template<class T>
    void
    ProjectionTools<T>::convertToRV2(const std::string path,
                                const int h , const int w,
                                const double vertical_angle_up,
                                const double vertical_angle_down,
                                const std::string cloudName,
                                const std::string outName)
    {
        getPoint(path, cloudName);

        double fov_up = vertical_angle_up / 180 * M_PI;
        double fov_down = vertical_angle_down / 180 * M_PI;

// вынести все эти данные в одну структуру
        std::vector<double> range;
        std::vector<double> phi;
        std::vector<double> theta;
        std::vector<double> height;
        std::vector<double> intensity;

        for(const auto& point : cloud->points)
        {
            double r = std::sqrt( (point.x * point.x) + (point.y * point.y) + (point.z * point.z) );
            double p = std::atan2(point.x , point.y);
            double th = std::asin(point.z/r);
            
            range.push_back(r);
            phi.push_back(p);
            theta.push_back(th);
            height.push_back(point.z);
            intensity.push_back(point.intensity);
        }

// находим индексы по горизонтали и вертикали
        std::vector<double> proj_x;
        std::vector<double> proj_y;

        for (uint i = 0; i < cloud->size(); ++i )
        {
            proj_x.push_back( 0.5 * ( phi[i] / M_PI + 1.0 ) * w);
            proj_y.push_back( (fov_up - theta[i]) / (fov_up - fov_down) * h );
        }

// приведем индексы к границам [0, H -1] [0, W -1]
        for (uint i = 0; i < cloud->size(); ++i)
        {
            proj_x[i] = std::floor(proj_x[i]);
            proj_y[i] = std::floor(proj_y[i]);

            proj_x[i] = std::min(w - 1.d, proj_x[i]);
            proj_x[i] = std::max(0.d, proj_x[i]); // возможно надо перевести в int32;
            
            proj_y[i] = std::min(h - 1.d, proj_y[i]);
            proj_y[i] = std::max(0.d, proj_y[i]); // возможно надо перевести в int32;            
        }

// упорядочим элементы по уменьшению r
        std::vector<size_t> order(range.size());
        std::iota(order.begin(), order.end(), 0);

        std::sort(order.begin(), order.end(),
                [&range](int a, int b) {return range[a] < range[b];});

        std::vector<double> range_order(cloud->size());
        std::vector<double> phi_order(cloud->size());
        std::vector<double> theta_order(cloud->size());
        std::vector<double> height_order(cloud->size());
        std::vector<double> intensity_order(cloud->size());
        std::vector<double> proj_x_order(cloud->size());
        std::vector<double> proj_y_order(cloud->size());

        for(uint i = 0; i < cloud->size(); ++i)
        {
            static uint order_count = 0;

            range_order[i] =    range[order[order_count]];
            phi_order[i] =      phi[order[order_count]];
            theta_order[i] =    theta[order[order_count]];
            height_order[i] =   height[order[order_count]];
            intensity_order[i] = intensity[order[order_count]];
            proj_x_order[i] =   proj_x[order[order_count]];
            proj_y_order[i] =   proj_y[order[order_count]];

            ++order_count;
        }

        std::vector<std::vector<double>> range_map      (h, std::vector<double>(w, 0.0));        
        std::vector<std::vector<double>> intensity_map  (h, std::vector<double>(w, 0.0));
        std::vector<std::vector<double>> height_map     (h, std::vector<double>(w, 0.0));
        std::vector<std::vector<double>> angel_map      (h, std::vector<double>(w, 0.0));
        std::vector<std::vector<double>> occupancy_map  (h, std::vector<double>(w, 0.0));


//Заполним итоговые представления значениями r,intensity,height,phi,occupancy
        for (uint i = 0; i < cloud->size(); ++i)
        {
            range_map[proj_y_order[i]][proj_x_order[i]] = range_order[i];

            intensity_map[proj_y_order[i]][proj_x_order[i]] = intensity_order[i];
            height_map[proj_y_order[i]][proj_x_order[i]] = height_order[i];
            angel_map[proj_y_order[i]][proj_x_order[i]] = phi_order[i] * 180.0 / M_PI;
            occupancy_map[proj_y_order[i]][proj_x_order[i]] = range_order[i];
        }

        
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) 
                occupancy_map[y][x] = (occupancy_map[y][x] > 0) ? 1 : 0;
          
//Нормализуем от 0 до 1
        double range_max = *(std::max_element(range_order.begin(), range_order.end()));
        double intensity_max =*(std::max_element(intensity_order.begin(), intensity_order.end()));
        double height_max = *(std::max_element(height_order.begin(), height_order.end()));
        double height_min = *(std::min_element(height_order.begin(), height_order.end()));

        double angle_max = *(std::max_element(phi_order.begin(), phi_order.end()));
        double angle_min = *(std::min_element(phi_order.begin(), phi_order.end()));

        for (uint i = 0; i < cloud->size(); ++i)
        {
            range_map[proj_y_order[i]][proj_x_order[i]] /= range_max;

            intensity_map[proj_y_order[i]][proj_x_order[i]] /= intensity_max;

            height_map[proj_y_order[i]][proj_x_order[i]] -= height_min;
            height_map[proj_y_order[i]][proj_x_order[i]] /= height_max;

            angel_map[proj_y_order[i]][proj_x_order[i]] -= angle_min;
            angel_map[proj_y_order[i]][proj_x_order[i]] /= angle_max;
        }

//Сделать облако точек

        pcl::PointCloud<pcl::PointXYZI>::Ptr rv_cloud (new pcl::PointCloud<pcl::PointXYZI>);

        for (uint i = 0 ; i < cloud->size(); ++i)
        {
            pcl::PointXYZI point;
            point.x =  proj_x_order[i];
            point.y =  proj_y_order[i];
            point.z =  0; // возможно не надо
            point.intensity = intensity_order[i];

            rv_cloud->push_back(point);
        }

//Фигарем 3 канальное изображение
        cv::Mat RV_map(h, w, CV_64FC3);

        for (uint i = 0; i < cloud->size(); ++i)
        {
            cv::Vec3d* ptr = RV_map.ptr<cv::Vec3d>(proj_y_order[i]);

            ptr[static_cast<int>(proj_x_order[i])][0] = range_map[proj_y_order[i]][proj_x_order[i]];
            ptr[static_cast<int>(proj_x_order[i])][1] = intensity_map[proj_y_order[i]][proj_x_order[i]];
            ptr[static_cast<int>(proj_x_order[i])][2] = occupancy_map[proj_y_order[i]][proj_x_order[i]];
            
        }

       pcl::io::savePCDFileASCII("outputRV2.pcd", *rv_cloud);

        cv::Mat RV_img;
        RV_map.convertTo(RV_img, CV_8UC3, 255.0);
        cv::imshow("Density Map Float as Image", RV_img);
        cv::waitKey(0);

// в итоге получили характеристик (Каналов )\
        Канал 0: Нормированная дальность (чем ближе объект, тем ярче) \
        Канал 1: Интенсивность отражения (зависит от материала) \
        Канал 2: Высота точки над землей \
        Канал 3: Горизонтальный угол обзора \
        Канал 4: Бинарная маска (есть/нет точка)
    }


    template<class T>
    void
    ProjectionTools<T>::FurthestPointSampling(const std::string path,
                                                const int sampleCount,
                                                const std::string cloudName,
                                                const std::string outName)
    {
        getPoint(path, cloudName);
        std::cout << "Cloud size: " << cloud->size() << std::endl;

        pcl::PointCloud<pcl::PointXYZI>::Ptr sampCloud (new pcl::PointCloud<pcl::PointXYZI>);
        sampCloud->resize(sampleCount);

        std::vector<size_t> points_left(cloud->size());
        std::iota(points_left.begin(), points_left.end(), 0);

        std::vector<size_t> sample_inds(sampleCount, 0);

        std::vector<double> dists(points_left.size(), std::numeric_limits<double>::infinity());

        std::random_device rd;
        std::mt19937 gen(rd());
        std::uniform_int_distribution<size_t> dist(0, points_left.size() - 1);

//Выберем случайную точку, сохраним ее индекс в sample_inds и удалим ее из массива points_left
        size_t selected = dist(gen);
        sample_inds[0] = points_left[selected]; 

        auto it = std::find(points_left.begin(), points_left.end(), selected);
        points_left.erase(it);

        for (uint i = 1; i < sampleCount; ++i)
        {
            auto last_add = sample_inds[i-1];

            std::vector<double> dist_to_last_added_point (cloud->size(), 0.0);

            //Находим дистанцию для текущей точки и действующими индексами
            for (uint j = 0; j < cloud->size(); ++j)
            {
                double dx = cloud->points[last_add].x - cloud->points[points_left[j]].x;
                double dy = cloud->points[last_add].y - cloud->points[points_left[j]].y;
                double dz = cloud->points[last_add].z - cloud->points[points_left[j]].z;

                double _dist = std::sqrt((dx * dx) + (dy * dy)  + (dz *dz));
                dist_to_last_added_point[j] = _dist;
            }

            for (size_t j = 0; j < points_left.size(); ++j)
            {
                size_t point_index = points_left[j];
                dists[point_index] = std::min(dist_to_last_added_point[point_index], dists[point_index]);
            }


            size_t max_index_in_points_left = 0;
            double max_dist = -1.0;
            
            for (size_t j = 0; j < points_left.size(); ++j)
            {
                size_t point_index = points_left[j];
                if (dists[point_index] > max_dist)
                {
                    max_dist = dists[point_index];
                    max_index_in_points_left = j;
                }
            }

            selected = points_left[max_index_in_points_left]; // это глобальный индекс точки
            sample_inds[i] = selected;

            points_left.erase(points_left.begin() + max_index_in_points_left);
        }

        for ( size_t i = 0 ; i < sampleCount; ++i)
            sampCloud->push_back(cloud->points[sample_inds[i]]);

        pcl::io::savePCDFileASCII("SmapleCloud_" + std::to_string(sampleCount) + ".pcd", *sampCloud);
    }




    template<class T>
    void 
    ProjectionTools<T>::VoxelEncode(const std::string path, std::pair<int,int>x_range,
                                    std::pair<int,int>y_range, std::pair<int,int>z_range,
                                    std::vector<double>voxel_size,
                                    int max_point,
                                    const std::string cloudName,
                                    const std::string outNameCloud)
    {
        getPoint(path, cloudName);

//Сдвигаем координаты , чтобы избиватся от отрицательный чисел
        for(auto& point : cloud->points)
        {
            point.x = point.x - x_range.first;
            point.y = point.y - y_range.first;
            point.z = point.z - z_range.first;
        }

        std::vector<double> gridSize (3, 0.0);

        gridSize[0] = (x_range.second - x_range.first) / voxel_size[0];
        gridSize[1] = (y_range.second - y_range.first) / voxel_size[1];
        gridSize[2] = (z_range.second - z_range.first) / voxel_size[2];


//Поиск вокселя для каждой точки
        std::vector<std::vector<double>> voxelIndex (cloud->size(), std::vector<double>(3, 0.0));
        
        for( size_t i = 0; i < cloud->size(); ++i)
        {
            voxelIndex[i][0] = std::floor(cloud->points[i].x / voxel_size[0]);
            voxelIndex[i][1] = std::floor(cloud->points[i].y / voxel_size[1]);
            voxelIndex[i][2] = std::floor(cloud->points[i].z / voxel_size[2]);
        }

//Фильтруем воксели которые выходят за координаты

        pcl::PointCloud<pcl::PointXYZI>::Ptr boudCloud (new pcl::PointCloud<pcl::PointXYZI>);
        std::vector<std::vector<double>> boundVoxelIndex;

        for(uint i = 0; i < cloud->size(); ++i)
        {
            if  ( (voxelIndex[i][0] >= 0 && voxelIndex[i][0] < gridSize[0]) &&
                  (voxelIndex[i][1] >= 0 && voxelIndex[i][1] < gridSize[1]) &&
                  (voxelIndex[i][2] >= 0 && voxelIndex[i][2] < gridSize[2]))
                  {
                    boudCloud->push_back(cloud->points[i]);
                    boundVoxelIndex.push_back(voxelIndex[i]);
                  }
        }

        std::map<std::vector<double>, int> voxelCount;
        std::multimap<std::vector<double>, pcl::PointXYZI> voxelPoint;

        for (uint i = 0; i < boundVoxelIndex.size(); ++i)
            if (voxelCount[boundVoxelIndex[i]] < max_point)
            {
                voxelCount[boundVoxelIndex[i]]++;
                voxelPoint.insert({boundVoxelIndex[i], boudCloud->points[i]});
            }

        pcl::PointCloud<pcl::PointXYZI>::Ptr VoxelCloud (new pcl::PointCloud<pcl::PointXYZI>);
        pcl::PointCloud<pcl::PointXYZI>::Ptr CenterCloud (new pcl::PointCloud<pcl::PointXYZI>);

        for (uint i = 0; i < boundVoxelIndex.size(); ++i)
        {
            auto range = voxelPoint.equal_range(boundVoxelIndex[i]);

            pcl::PointXYZI point;

            for (auto it = range.first; it != range.second; ++it)
            {
                point.x = point.x + it->second.x;
                point.y = point.y + it->second.y;
                point.z = point.z + it->second.z;
                point.intensity = point.intensity + it->second.intensity;
            }
//находим среднее значение
            point.x = point.x / voxelCount[boundVoxelIndex[i]];
            point.y = point.y / voxelCount[boundVoxelIndex[i]];
            point.z = point.z / voxelCount[boundVoxelIndex[i]];
            point.intensity = point.intensity / voxelCount[boundVoxelIndex[i]];

            VoxelCloud->push_back(point);

            int voxel_x = static_cast<int>(boundVoxelIndex[i][0]);
            int voxel_y = static_cast<int>(boundVoxelIndex[i][1]);
            int voxel_z = static_cast<int>(boundVoxelIndex[i][2]);


            double center_x = (voxel_x + 0.5) * voxel_size[0] + x_range.first;
            double center_y = (voxel_y + 0.5) * voxel_size[1] + y_range.first;
            double center_z = (voxel_z + 0.5) * voxel_size[2] + z_range.first;

            point.x = center_x;
            point.y = center_y;
            point.z = center_z;

            CenterCloud->push_back(point);
        }

        pcl::io::savePCDFileASCII("VoxelCloud_" + std::to_string(max_point) + ".pcd", *VoxelCloud);
        pcl::io::savePCDFileASCII("CenterVoxelCloud_" + std::to_string(max_point) + ".pcd", *CenterCloud);
    }