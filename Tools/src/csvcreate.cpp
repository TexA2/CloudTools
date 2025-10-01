#include <csvcreate.hpp>

    Csv::Csv(const std::string head) : _head (head){}

    void Csv::rgbToCsv(const std::string path)
    {
        std::ofstream outFile;
        outFile.open(path+"/objects.csv");
        outFile << _head << std::endl;

        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZRGB>);

        if(pcl::io::loadPCDFile<pcl::PointXYZRGB>(path + "/cloud.pcd", *cloud) == -1)
        {
            std::cerr << "Error: Could not read PCD file!" << std::endl;
        } 

        for (const auto& point : *cloud)
        {
            if (point.x == 0 && point.y == 0 && point.z == 0 )continue;
            
            outFile << point.x << ","
                    << point.y << ","
                    << point.z << ","
                    << float(point.r) << ","
                    << float(point.g) << ","
                    << float(point.b) << ",";

            if (point.r == 255 && point.g == 0 && point.b == 255)
                outFile << "road";
            else if (point.r == 255 && point.g == 255 && point.b == 0)
                outFile << "pedestrian";
            else if (point.r == 255 && point.g == 0 && point.b == 0)
                outFile << "car";
            else 
                outFile << "Nan";

            outFile << std::endl;
        } 

        outFile.close();
        std::cout << "CSV file created successfully !" << std::endl;
    }

    void Csv::mergeRgbIntensutyCsv(const std::string path)
    {
        std::ofstream outFile;
        outFile.open(path+"/objects.csv");
        outFile << _head << std::endl;

        pcl::PointCloud<pcl::PointXYZI>::Ptr cloudI (new pcl::PointCloud<pcl::PointXYZI>);
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloudRGB (new pcl::PointCloud<pcl::PointXYZRGB>);

        pcl::io::loadPCDFile<pcl::PointXYZI>(path + "/cloudI.pcd", *cloudI);
        pcl::io::loadPCDFile<pcl::PointXYZRGB>(path + "/cloudRGB.pcd", *cloudRGB);

        pcl::Indices unused;
        pcl::removeNaNFromPointCloud(*cloudI, *cloudI ,unused);
        pcl::removeNaNFromPointCloud(*cloudRGB, *cloudRGB ,unused);

        for (const auto& pointI : *cloudI)
            for(const auto& pointRGB : *cloudRGB)
            {
                if ( pointI.x == 0 && pointI.y == 0 && pointI.z == 0) break;
                
                if ( pointRGB.x == pointI.x &&
                     pointRGB.y == pointI.y &&
                     pointRGB.z == pointI.z)
                {
                    outFile << pointI.x << ","
                            << pointI.y << ","
                            << pointI.z << ","
                            << pointI.intensity << "," ;

                    if (pointRGB.r == 255 && pointRGB.g == 0 && pointRGB.b == 255)
                        outFile << "1"; // road
                    else if (pointRGB.r == 255 && pointRGB.g == 255 && pointRGB.b == 0)
                        outFile << "2"; // pedestrian
                    else if (pointRGB.r == 255 && pointRGB.g == 0 && pointRGB.b == 0)
                        outFile << "3"; // car
                    else 
                        outFile << "0"; // NaN

                    outFile << std::endl;

                    break;
                }
            }

        outFile.close();  
        std::cout << "CSV file created successfully ! " <<  path << std::endl;
    }

    void Csv::recMergeRgbIntensutyCsv(const std::string path)
    {
        for (const auto& entry : fs::directory_iterator(path))
        {
            if (entry.is_directory()) mergeRgbIntensutyCsv(entry.path().string());
        }
    }

    void Csv::simpleCsv(const std::string path)
    {
        std::ofstream outFile;
        outFile.open(path+"/objectsSimple.csv");
        outFile << _head << std::endl;


        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud (new pcl::PointCloud<pcl::PointXYZI>);

        if(pcl::io::loadPCDFile<pcl::PointXYZI>(path + "/cloud.pcd", *cloud) == -1)
        {
            std::cerr << "Error: Could not read PCD file!" << std::endl;
        } 

        for (const auto& point : *cloud)
        {
            if (point.x == 0 && point.y == 0 && point.z == 0 )continue;
            
            outFile << point.x << ","
                    << point.y << ","
                    << point.z << ","
                    << point.intensity << ",";
                    outFile << "0";  // это типо Классификация  возможно она даже не нужна

            outFile << std::endl;
        } 

        outFile.close();
        std::cout << "CSV file created successfully !" << std::endl;

    }