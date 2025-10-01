#include <projection.hpp>
#include <csvcreate.hpp>


int main(){

    ProjectionTools<pcl::PointXYZI> test;
    ProjectionTools<pcl::PointXYZRGB> test2;


    //test.convertToBEV("../clouds/Test", {-40, 40}, {-80, 80}, {-2,2}, 0.1);

    // test.convertToBEV("../clouds/Test", {-30, 30}, {-30, 30}, {-2,2}, 60.5/256);

    // uint i = 0;
    // for(const auto& entry : fs::directory_iterator("/app/Server/Tools/Cloud/lidar_scan_save/SCANSfinal"))
    // { 
    //     std::cout << entry.path().filename() << " i =  "<< i << " --> ";
    //     if (entry.is_regular_file() )
    //         test.convertToBEV("/app/Server/Tools/Cloud/lidar_scan_save/SCANSfinal", {-30, 30}, {-30, 30}, {-2,2}, 60.5/256,
    //                             entry.path().filename(),
    //                             "bev" + std::to_string(i)+".pcd",
    //                             "image"+std::to_string(i)+".png");

    //     ++i;
    // }        
    
    //test.FurthestPointSampling("../clouds/Test", 20000);
    
    //convertToRange(entry.path().string(),img_h, img_w, center_coorditan);

    //test.VoxelEncode("../clouds/Test", {-30, 30}, {-30, 30}, {-2,2}, {1.d,1.d,0.2});
    test.VoxelEncode("/app/Server/Tools/Cloud/SampleFolder/Orthographic_projection", {-30, 30}, {-30, 30}, {-2,2}, {1.d,1.d,0.2});





    return 0;
}