#include "./vision.h"


void Vision::Retinex(void){

	// cv::Matに変換
	//cv::Ptr<IplImage> PtrImage = cvLoadImage;
	/*cv::Mat image_R, image_G, image_B;
	image_R = cv::cvarrToMat(images.R);
	image_G = cv::cvarrToMat(images.G);
	image_B = cv::cvarrToMat(images.B);

	cv::Mat gaussian_R, gaussian_G, gaussian_B;*/

	// RGBそれぞれにガウしゃんフィルタ適用（σ = 20）
	//cv::GaussianBlur(image_R, gaussian_R, )



	//cv::Mat Mat_camera(images.camera, true); // データをコピーする
	//CV_Assert(reinterpret_cast<uchar*>(images.camera->imageData) != Mat_camera.data);

	//cv::Mat gaussian;

	//Gaussian_1(50).filter_xy(Mat_camera, gaussian);

	//cv::imshow("gaussian", gaussian);

}