#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h> // icp算法
#include <boost/thread/thread.hpp>
#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/console/time.h>   // 利用控制台计算时间
#include<opencv2/core/core.hpp>
#include<cmath>
using namespace std;
cv::Mat euler2mat(cv::Vec3d euler) {
	float yaw = euler[0]  * M_PI / 180;
	float pitch = euler[1] * M_PI / 180;
	float roll = euler[2] * M_PI / 180;

	cv::Mat Rz = (cv::Mat_<float>(3, 3) << std::cos(yaw), -std::sin(yaw), 0,
		std::sin(yaw), std::cos(yaw), 0,
		0, 0, 1);
	cv::Mat Ry = (cv::Mat_<float>(3, 3) << std::cos(pitch), 0, std::sin(pitch),
		0, 1, 0,
		-std::sin(pitch), 0, std::cos(pitch));
	cv::Mat Rx = (cv::Mat_<float>(3, 3) << 1, 0, 0,
		0, std::cos(roll), -std::sin(roll),
		0, std::sin(roll), std::cos(roll));

	cv::Mat R = Rz * Ry * Rx;
	return R;
}


// m44_r 机械臂末端到base， 
//std::vector<float> m44_r = { 1 , 2, 3 , 4, 5 };
// Eigen::Vector3f pt_2f_homo{ x, y, 1.f };
pcl::PointXYZ base(std::vector<float> m44_r, Eigen::Vector4f pt_2f_homo) {

	cv::Vec3d euler;
	euler[0] = m44_r[5];
	euler[1] = m44_r[4];
	euler[2] = m44_r[3];
	cv::Mat R = euler2mat(euler);                         // 欧拉角转矩阵
	Eigen::Matrix<float, 4, 4> M44_rr;
	M44_rr << R.at<float>(0, 0), R.at<float>(0, 1), R.at<float>(0, 2), m44_r[0],
		R.at<float>(1, 0), R.at<float>(1, 1), R.at<float>(1, 2), m44_r[1],
		R.at<float>(2, 0), R.at<float>(2, 1), R.at<float>(2, 2), m44_r[2],
		0.0, 0.0, 0.0, 1.0;


	Eigen::Matrix<float, 4, 4> M44_rr_inv = M44_rr.inverse();
	Eigen::Matrix4Xf M41_P = M44_rr_inv * pt_2f_homo;
	// std::cout << M41_P << std::endl;
	pcl::PointXYZ point;
	point.x = M41_P(0, 0);   
	point.y = M41_P(1, 0);    
	point.z = M41_P(2, 0);   
	return point;
}


int
main(int argc, char** argv)
{
	pcl::PointXYZ point1(-20.3568 ,0,182.638);
	pcl::PointXYZ point2(47.2578 , 0 , 226.949);
	pcl::PointXYZ point3(6.27251, 0, 218.501);
	pcl::PointXYZ point4(-1.58293, 0 ,228.313);
	pcl::PointXYZ point5(-27.7538, 0 ,186.252);
	pcl::PointXYZ point6(-27.2078 ,0, 178.15);
	pcl::PointXYZ point7(2.40035 ,0 ,181.828);
	pcl::PointXYZ point8(5.6449 ,0 ,168.991);
	
	pcl::console::TicToc time;
	// --------------------加载源点云-----------------------
	pcl::PointCloud<pcl::PointXYZ>::Ptr source(new pcl::PointCloud<pcl::PointXYZ>);
	source->push_back(point1);
	source->push_back(point2);
	source->push_back(point3);
	source->push_back(point4);
	source->push_back(point5);
	source->push_back(point6);
	source->push_back(point7);
	source->push_back(point8);
	//pcl::io::loadPCDFile<pcl::PointXYZ>("辅1.pcd", *source);

	cout << "从源点云中读取 " << source->size() << " 个点" << endl;

	// -------------------加载目标点云----------------------
	pcl::PointCloud<pcl::PointXYZ>::Ptr target(new pcl::PointCloud<pcl::PointXYZ>);

	//pcl::io::loadPCDFile<pcl::PointXYZ>("主.pcd", *target);


	Eigen::Vector4f pt_2f_homo{ 204.317, 650.329 ,-234.619, 1 };
	std::vector<float> m44_r = { 212.695 ,616.838 ,- 178.096, - 9.437, - 4.008, 93.407 };
	pcl::PointXYZ _1 = base(m44_r, pt_2f_homo);

	m44_r = { 151.517, 613.740, - 146.117, - 1.847 ,- 9.113 ,93.302 };
	pcl::PointXYZ _2 = base(m44_r, pt_2f_homo);

	 m44_r = { 191.633, 600.572, - 157.249,- 2.844, - 19.333, 93.548 };
	pcl::PointXYZ _3 = base(m44_r, pt_2f_homo);

	 m44_r = { 220.693, 600.562, - 149.927 ,8.186, - 21.311 ,96.671 };
	pcl::PointXYZ _4 = base(m44_r, pt_2f_homo);

	 m44_r = { 239.278, 613.789 ,- 185.328 ,7.027, - 12.182, 96.063 };
	pcl::PointXYZ _5 = base(m44_r, pt_2f_homo);
	m44_r = { 226.967, 612.782 ,- 186.143 ,- 4.806 ,- 9.555, 96.448 };
	pcl::PointXYZ _6 = base(m44_r, pt_2f_homo);

	 m44_r = { 201.274, 609.423, - 186.579 ,2.758 ,- 10.604 ,91.711 };
	pcl::PointXYZ _7 = base(m44_r, pt_2f_homo);

	m44_r = { 198.143 ,609.865 ,- 196.840 ,3.282 ,- 7.153, 91.630	};
	pcl::PointXYZ _8 = base(m44_r, pt_2f_homo);
	std::cout << " _1 " << _1.x << " " << _1.y << " " << _1.z << endl;
	std::cout << " _2 " << _2.x << " " << _2.y << " " << _2.z << endl;
	std::cout << " _3 " << _3.x << " " << _3.y << " " << _3.z << endl;
	std::cout << " _4 " << _4.x << " " << _4.y << " " << _4.z << endl;
	std::cout << " _5 " << _5.x << " " << _5.y << " " << _5.z << endl;
	std::cout << " _6 " << _6.x << " " << _6.y << " " << _6.z << endl;
	std::cout << " _7 " << _7.x << " " << _7.y << " " << _7.z << endl;
	std::cout << " _8 " << _8.x << " " << _8.y << " " << _8.z << endl;
	target->push_back(_1);
	target->push_back(_2);
	target->push_back(_3);
	target->push_back(_4);
	target->push_back(_5);
	target->push_back(_6);
	target->push_back(_7);
	target->push_back(_8);

	cout << "从目标点云中读取 " << target->size() << " 个点" << endl;

	time.tic();
	//--------------------初始化ICP对象--------------------
	pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;

	//----------------------icp核心代码--------------------
	icp.setInputSource(source);            // 源点云
	icp.setInputTarget(target);            // 目标点云
	icp.setTransformationEpsilon(1e-7);   // 为终止条件设置最小转换差异
	//icp.setMaxCorrespondenceDistance(10);  // 设置对应点对之间的最大距离（此值对配准结果影响较大）。
	icp.setEuclideanFitnessEpsilon(1e-5);  // 设置收敛条件是均方误差和小于阈值， 停止迭代；0.001
	icp.setMaximumIterations(2000);           // 最大迭代次数
	//icp.setUseReciprocalCorrespondences(true);//设置为true,则使用相互对应关系
	// 计算需要的刚体变换以便将输入的源点云匹配到目标点云
	pcl::PointCloud<pcl::PointXYZ>::Ptr icp_cloud(new pcl::PointCloud<pcl::PointXYZ>);
	icp.align(*icp_cloud);
	cout << "Applied " << 35 << " ICP iterations in " << time.toc() << " ms" << endl;
	cout << "\nICP has converged, score is " << icp.getFitnessScore() << endl;
	cout << "变换矩阵：\n" << icp.getFinalTransformation() << endl;
	// 使用创建的变换对为输入源点云进行变换
	pcl::transformPointCloud(*source, *icp_cloud, icp.getFinalTransformation());
	//pcl::io::savePCDFileASCII ("666.pcd", *icp_cloud);
	// ----------------点云可视化----------------------
	boost::shared_ptr<pcl::visualization::PCLVisualizer>viewer(new pcl::visualization::PCLVisualizer("ICP配准结果"));
	viewer->setBackgroundColor(0, 0, 0);  //设置背景颜色为黑色

	//	// 对转换后的源点云着色 (green)可视化.
	//pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>source_color(source, 0, 0, 255);
	//viewer->addPointCloud<pcl::PointXYZ>(source, source_color, "source cloud");
	//viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "source cloud");


	// 对目标点云着色可视化 (red).
	pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>target_color(target, 255, 0, 0);
	viewer->addPointCloud<pcl::PointXYZ>(target, target_color, "target cloud");
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "target cloud");
	// 对源点云着色可视化 (blue).
	pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>source_color(source, 0, 0, 255);
	viewer->addPointCloud<pcl::PointXYZ>(source, source_color, "source cloud");
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE,1, "source cloud");
		
		// 对转换后的源点云着色 (green)可视化.
	pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ>icp_color(icp_cloud, 0, 255, 0);
	viewer->addPointCloud<pcl::PointXYZ>(icp_cloud, icp_color, "icp cloud");
	viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 1, "icp cloud");


	// 启动可视化
	//viewer->addCoordinateSystem(0.1);  //显示XYZ指示轴
	//viewer->initCameraParameters();   //初始化摄像头参数
	while (!viewer->wasStopped())
	{
		viewer->spinOnce(100);
		boost::this_thread::sleep(boost::posix_time::microseconds(100000));
	}

	system("pause");

	return (0);
}



