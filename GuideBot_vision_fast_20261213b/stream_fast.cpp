#include <librealsense2/rs.hpp>
#include <librealsense2/rsutil.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>
#include <sstream>
#include <vector>
#include <chrono>
#include <cstring>
#include <cmath>
using Clock=std::chrono::steady_clock;
struct Rays {float a[3],b[3];};
// Same corner projection and nearest-depth collision rule as rs2::align.
struct FastAlign {
 rs2_intrinsics target;rs2_extrinsics extr;int w,h;std::vector<Rays> rays;
 FastAlign(rs2::video_stream_profile depth,rs2::video_stream_profile color):target(color.get_intrinsics()),extr(depth.get_extrinsics_to(color)),w(depth.width()),h(depth.height()),rays(w*h){
  for(float k:target.coeffs)if(std::abs(k)>1e-9)throw std::runtime_error("Nonzero color distortion unsupported by fast pinhole projection");
  auto intr=depth.get_intrinsics();
  for(int y=0;y<h;y++)for(int x=0;x<w;x++)for(int k=0;k<2;k++){
   float uv[2]={x+(k?.5f:-.5f),y+(k?.5f:-.5f)},p[3],q[3];rs2_deproject_pixel_to_point(p,&intr,uv,1.f);
   rs2_transform_point_to_point(q,&extr,p);float *r=k?rays[y*w+x].b:rays[y*w+x].a;
   for(int j=0;j<3;j++)r[j]=q[j]-extr.translation[j];
  }
 }
 cv::Mat run(rs2::depth_frame depth){
  cv::Mat out(target.height,target.width,CV_16UC1,cv::Scalar(0));const auto *raw=(const uint16_t*)depth.get_data();float unit=depth.get_units();int stride=depth.get_stride_in_bytes()/2;
  for(int y=0;y<h;y++)for(int x=0;x<w;x++){
   uint16_t d=raw[y*stride+x];if(!d)continue;float z=d*unit;auto &r=rays[y*w+x];int px[2],py[2];
   for(int k=0;k<2;k++){const float *p=k?r.b:r.a;float zz=z*p[2]+extr.translation[2];
    px[k]=int((z*p[0]+extr.translation[0])/zz*target.fx+target.ppx+.5f);
    py[k]=int((z*p[1]+extr.translation[1])/zz*target.fy+target.ppy+.5f);
   }
   if(px[0]<0||py[0]<0||px[1]>=target.width||py[1]>=target.height)continue;
   for(int yy=py[0];yy<=py[1];yy++){auto *row=out.ptr<uint16_t>(yy);for(int xx=px[0];xx<=px[1];xx++)if(!row[xx]||d<row[xx])row[xx]=d;}
  }return out;
 }
};
int main(int argc,char**argv){try{
 bool validate=argc>1&&std::string(argv[1])=="--validate",bench=argc>1&&std::string(argv[1])=="--bench";
 rs2::context ctx;auto devices=ctx.query_devices();if(devices.size()!=1)throw std::runtime_error("Expected exactly one camera");
 if(argc>1&&std::string(argv[1])=="--reset"){devices[0].hardware_reset();return 0;}
 rs2::pipeline pipeline(ctx);rs2::config reference_config;
 reference_config.enable_stream(RS2_STREAM_COLOR,640,480,RS2_FORMAT_BGR8,30);
 reference_config.enable_stream(RS2_STREAM_DEPTH,640,480,RS2_FORMAT_Z16,30);
 auto reference_profile=reference_config.resolve(pipeline);
 auto virtual_intr=reference_profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>().get_intrinsics();
 rs2::config config;
 config.enable_stream(RS2_STREAM_COLOR,validate?640:424,validate?480:240,RS2_FORMAT_BGR8,validate?30:60);
 config.enable_stream(RS2_STREAM_DEPTH,validate?640:480,validate?480:270,RS2_FORMAT_Z16,validate?30:60);
 auto active=pipeline.start(config);auto cp=active.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>();auto dp=active.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>();
 FastAlign align(dp,cp);if(!validate)align.target=virtual_intr;auto intr=align.target,source=cp.get_intrinsics();
 for(float k:source.coeffs)if(std::abs(k)>1e-9)throw std::runtime_error("Color remap distortion unsupported");
 cv::Mat mx(intr.height,intr.width,CV_32F),my(intr.height,intr.width,CV_32F);
 for(int y=0;y<intr.height;y++)for(int x=0;x<intr.width;x++){mx.at<float>(y,x)=(x-intr.ppx)/intr.fx*source.fx+source.ppx;my.at<float>(y,x)=(y-intr.ppy)/intr.fy*source.fy+source.ppy;}
 cv::setNumThreads(1);rs2::align legacy(RS2_STREAM_COLOR);
 for(int i=0;i<15;i++)pipeline.wait_for_frames();
 double sum=0;uint64_t diffs=0,valid=0;auto begin=Clock::now();int frames=0;
 while(std::cout.good()){
  auto f=pipeline.wait_for_frames();auto c=f.get_color_frame();auto d=f.get_depth_frame();auto t=Clock::now();auto depth=align.run(d);
  cv::Mat src(c.get_height(),c.get_width(),CV_8UC3,(void*)c.get_data(),c.get_stride_in_bytes()),color;
  if(validate)color=src;else cv::remap(src,color,mx,my,cv::INTER_LINEAR,cv::BORDER_CONSTANT);
  sum+=std::chrono::duration<double>(Clock::now()-t).count();frames++;
  if(validate){auto a=legacy.process(f).as<rs2::frameset>().get_depth_frame();const auto *v=(const uint16_t*)a.get_data();for(int y=0;y<intr.height;y++)for(int x=0;x<intr.width;x++){auto b=v[y*a.get_stride_in_bytes()/2+x],n=depth.at<uint16_t>(y,x);diffs+=b!=n;valid+=b>0;}}
  if(validate||bench){if(frames>=120){std::cout<<"fps="<<frames/std::chrono::duration<double>(Clock::now()-begin).count()<<" fast_align_remap_ms="<<sum*1000/frames<<" different_pixels="<<diffs<<" legacy_valid="<<valid<<std::endl;break;}continue;}
  std::ostringstream meta;meta<<"{\"width\":"<<intr.width<<",\"height\":"<<intr.height<<",\"fx\":"<<intr.fx<<",\"fy\":"<<intr.fy<<",\"cx\":"<<intr.ppx<<",\"cy\":"<<intr.ppy<<",\"distortion_model\":"<<int(intr.model)<<",\"distortion_coeffs\":[0,0,0,0,0],\"depth_units_m\":"<<d.get_units()<<",\"depth_aligned_to\":\"color\",\"color_timestamp_ms\":"<<c.get_timestamp()<<",\"depth_timestamp_ms\":"<<d.get_timestamp()<<",\"frame_number\":"<<c.get_frame_number()<<",\"native_color_width\":"<<c.get_width()<<",\"native_color_height\":"<<c.get_height()<<",\"configured_fps\":60,\"geometry\":\"calibrated_640x480_virtual_pinhole\",\"alignment_ms\":"<<std::chrono::duration<double>(Clock::now()-t).count()*1000<<"}";
  auto header=meta.str();uint32_t size=header.size();std::cout.write((const char*)&size,4);std::cout.write(header.data(),header.size());std::cout.write((const char*)color.data,color.total()*color.elemSize());std::cout.write((const char*)depth.data,depth.total()*depth.elemSize());std::cout.flush();
 }
 pipeline.stop();return 0;
 }catch(std::exception&e){std::cerr<<e.what()<<std::endl;return 1;}}
