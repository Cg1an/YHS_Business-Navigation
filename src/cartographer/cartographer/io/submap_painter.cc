/*
 * Copyright 2017 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer/io/submap_painter.h"

#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/3d/submap_3d.h"

namespace cartographer {
namespace io {
namespace {

std::set<std::pair<int,int>> clear_occ_;
std::vector<std::pair<double,double>> clear_occ_offset_;
std::map<std::string, std::set<std::pair<int, int>>> submap_id_occ_;
int submap_size = 0;
std::string submap_id;
bool need_ = false;
bool can_clear_ = false;
std::vector<float> robot_position_last_;

struct Point {
    int x;
    int y;
};

struct Rectangle {
    Point center;  
    Point direction;    
    int length;      
    int width;      
};

Rectangle rect_;

cairo_matrix_t final_submap_offset_;

unsigned char* final_submap_src_data_;
int final_submap_src_width_;
int final_submap_src_height_;
int final_submap_src_stride_;

int Distance(const Point& p1, const Point& p2) {
    return static_cast<int>(std::round(std::sqrt((p2.x - p1.x) * (p2.x - p1.x) + (p2.y - p1.y) * (p2.y - p1.y))));
}

Rectangle CreateRectangle(int x1, int y1, int x2, int y2, int W) {
    Rectangle rect;

    int dx = x2 - x1;
    int dy = y2 - y1;
    double len = std::sqrt(dx * dx + dy * dy);
    double unit_dx = dx / len;  
    double unit_dy = dy / len;

    double extend_length = 25.0;  // 延长长度为1米
    int extended_x2 = static_cast<int>(x2 + unit_dx * extend_length);
    int extended_y2 = static_cast<int>(y2 + unit_dy * extend_length);

    rect.center = { (x1 + extended_x2) / 2, (y1 + extended_y2) / 2 };
    rect.length = Distance({x1, y1}, {extended_x2, extended_y2});
    rect.width = W;
    rect.direction = { static_cast<int>(std::round(unit_dx)), static_cast<int>(std::round(unit_dy)) };

    return rect;
}


bool IsPointInRectangle(const Rectangle& rect, const Point& p) {
    int dx = p.x - rect.center.x;
    int dy = p.y - rect.center.y;

    int local_x = dx * rect.direction.x + dy * rect.direction.y;
    int local_y = -dx * rect.direction.y + dy * rect.direction.x;

    return std::abs(local_x) * 2 <= rect.length && std::abs(local_y) * 2 <= rect.width;
}

Eigen::Affine3d ToEigen(const ::cartographer::transform::Rigid3d& rigid3) {
  return Eigen::Translation3d(rigid3.translation()) * rigid3.rotation();
}

void CairoPaintSubmapSlices(
    const double scale,
    /*const*/ std::map<::cartographer::mapping::SubmapId, SubmapSlice>& submaps,
    cairo_t* cr, std::function<void(const SubmapSlice&)> draw_callback) {
  cairo_scale(cr, scale, scale);

  //最后一个子图
  if(need_ && !submaps.empty()) {

    auto& submap_slice_final = submaps.rbegin()->second;
    const Eigen::Matrix4d homo =
      ToEigen(submap_slice_final.pose * submap_slice_final.slice_pose).matrix();

    cairo_save(cr);
    cairo_matrix_t matrix;
    cairo_matrix_init(&matrix, homo(1, 0), homo(0, 0), -homo(1, 1), -homo(0, 1),
                      homo(0, 3), -homo(1, 3));
    cairo_transform(cr, &matrix);

    const double submap_resolution = submap_slice_final.resolution;
    cairo_scale(cr, submap_resolution, submap_resolution);

    final_submap_src_data_ = cairo_image_surface_get_data(submap_slice_final.surface.get());
    final_submap_src_width_ = cairo_image_surface_get_width(submap_slice_final.surface.get());
    final_submap_src_height_ = cairo_image_surface_get_height(submap_slice_final.surface.get());
    final_submap_src_stride_ = cairo_image_surface_get_stride(submap_slice_final.surface.get());  

    cairo_get_matrix(cr, &matrix);

    // final_submap_offset_ = {matrix.x0,matrix.y0};
    final_submap_offset_ = matrix;

    cairo_restore(cr);
  }


  for (auto& pair : submaps) {
    const auto& submap_slice = pair.second;
    if (submap_slice.surface == nullptr) {
      return;
    }
    const Eigen::Matrix4d homo =
        ToEigen(submap_slice.pose * submap_slice.slice_pose).matrix();

    cairo_save(cr);
    cairo_matrix_t matrix;
    cairo_matrix_init(&matrix, homo(1, 0), homo(0, 0), -homo(1, 1), -homo(0, 1),
                      homo(0, 3), -homo(1, 3));

    cairo_transform(cr, &matrix);

    const double submap_resolution = submap_slice.resolution;
    cairo_scale(cr, submap_resolution, submap_resolution);

    if(need_)
    {
      cairo_matrix_t matrix_1;
      cairo_get_matrix(cr, &matrix_1);
      clear_occ_offset_.push_back({matrix_1.x0,matrix_1.y0});
    }

    std::stringstream ss;
    std::string str;
    ss << pair.first.trajectory_id << "." << pair.first.submap_index;
    ss >> str;
    submap_id = str;

    // Invokes caller's callback to utilize slice data in global cooridnate
    // frame. e.g. finds bounding box, paints slices.
    draw_callback(submap_slice);
    cairo_restore(cr);
  }
}

bool Has2DGrid(const mapping::proto::Submap& submap) {
  return submap.has_submap_2d() && submap.submap_2d().has_grid();
}

bool Has3DGrids(const mapping::proto::Submap& submap) {
  return submap.has_submap_3d() &&
         submap.submap_3d().has_low_resolution_hybrid_grid() &&
         submap.submap_3d().has_high_resolution_hybrid_grid();
}

}  // namespace

PaintSubmapSlicesResult PaintSubmapSlices(
    /*const*/ std::map<::cartographer::mapping::SubmapId, SubmapSlice>& submaps,
    const double resolution,
    const std::vector<float> robot_position) {
  Eigen::AlignedBox2f bounding_box;
  {
    auto surface = MakeUniqueCairoSurfacePtr(
        cairo_image_surface_create(kCairoFormat, 1, 1));
    auto cr = MakeUniqueCairoPtr(cairo_create(surface.get()));
    const auto update_bounding_box = [&bounding_box, &cr](double x, double y) {
      cairo_user_to_device(cr.get(), &x, &y);
      bounding_box.extend(Eigen::Vector2f(x, y));
    };

    CairoPaintSubmapSlices(
        1. / resolution, submaps, cr.get(),
        [&update_bounding_box](const SubmapSlice& submap_slice) {
          update_bounding_box(0, 0);
          update_bounding_box(submap_slice.width, 0);
          update_bounding_box(0, submap_slice.height);
          update_bounding_box(submap_slice.width, submap_slice.height);
        });
  }

  const int kPaddingPixel = 5;
  const Eigen::Array2i size(
      std::ceil(bounding_box.sizes().x()) + 2 * kPaddingPixel,
      std::ceil(bounding_box.sizes().y()) + 2 * kPaddingPixel);
  const Eigen::Array2f origin(-bounding_box.min().x() + kPaddingPixel,
                              -bounding_box.min().y() + kPaddingPixel);
  auto surface = MakeUniqueCairoSurfacePtr(
      cairo_image_surface_create(kCairoFormat, size.x(), size.y()));
  {
    auto cr = MakeUniqueCairoPtr(cairo_create(surface.get()));
    // cairo_set_source_rgba(cr.get(), 0.5, 0.0, 0.0, 1.0);
    cairo_set_source_rgba(cr.get(), 0.0, 0.0, 0.0, 0.0);
    cairo_paint(cr.get());
    cairo_translate(cr.get(), origin.x(), origin.y());


    clear_occ_.clear();
    clear_occ_offset_.clear();
    submap_id_occ_.clear();
    need_ = true;
    submap_size = submaps.size();

    //静止时不清除
    can_clear_ = false;
    if(!robot_position_last_.empty() && !robot_position.empty()) {
      float x_delta = robot_position_last_[0] - robot_position[0];
      float y_delta = robot_position_last_[1] - robot_position[1];

      float dist_delta = std::sqrt(x_delta * x_delta + y_delta * y_delta);

      if(dist_delta > 0.05 && dist_delta < 2.0) {
        can_clear_ = true;
      }
    }


    //创建矩形
    if(!robot_position_last_.empty() && !robot_position.empty()) {

      rect_ = CreateRectangle(robot_position_last_[2], robot_position_last_[3],\
                                       robot_position[2], robot_position[3], 50);
    }

    //上一次的位置
    robot_position_last_ = robot_position;

    CairoPaintSubmapSlices(1. / resolution, submaps, cr.get(),
                           [&cr,&robot_position](const SubmapSlice& submap_slice) {
                            //  cairo_set_source_surface(
                            //      cr.get(), submap_slice.surface.get(), 0., 0.);
                            //  cairo_paint(cr.get());
                            manual_blit_with_matrix_transform(cr.get(), submap_slice.surface.get(), robot_position);
                           });

    for (auto& pair : submaps) {
      auto& submap_slice = pair.second;
      if (submap_slice.surface == nullptr) {
        continue;
      }

      std::stringstream ss;
      std::string str;
      ss << pair.first.trajectory_id << "." << pair.first.submap_index;
      ss >> str;

      auto it = submap_id_occ_.find(str);
      if (it != submap_id_occ_.end()) {

        unsigned char* src_data = cairo_image_surface_get_data(submap_slice.surface.get());
        int src_width = cairo_image_surface_get_width(submap_slice.surface.get());
        int src_height = cairo_image_surface_get_height(submap_slice.surface.get());
        int src_stride = cairo_image_surface_get_stride(submap_slice.surface.get());  

        if(it->second.size() > 100) 
          continue;   
   

        for (const auto& [first, second] : it->second) {
          int src_x = first;
          int src_y = second;


            if (src_x < 0 || src_x >= src_width || src_y < 0 || src_y >= src_height) {
                continue;
            }        

            unsigned char* src_pixel = src_data + src_y * src_stride + src_x * 4;

            // printf("22222222222  :  %d,  %d,%d   %d,%d    %d,%d\r\n",index,p.first,p.second,src_x,src_y,src_pixel[3],src_pixel[2]);
            // printf("22222222222  :  %d,  %d,%d   %d,%d\r\n",index,src_x,src_y,src_pixel[3],src_pixel[2]);

            src_pixel[3] = 0;
            src_pixel[2] = 100;
          
        }
      }
    }
    // need_ = false;

    cairo_surface_flush(surface.get());
    
  }

  return PaintSubmapSlicesResult(std::move(surface), origin);
}

void manual_blit_with_matrix_transform(cairo_t* cr, cairo_surface_t* source_surface, const std::vector<float> robot_position) {
    // 获取当前的变换矩阵
    cairo_matrix_t matrix;
    cairo_get_matrix(cr, &matrix);

    // 获取源图像的像素数据
    unsigned char* src_data = cairo_image_surface_get_data(source_surface);
    int src_width = cairo_image_surface_get_width(source_surface);
    int src_height = cairo_image_surface_get_height(source_surface);
    int src_stride = cairo_image_surface_get_stride(source_surface);

    // 获取目标图像的像素数据
    cairo_surface_t* target_surface = cairo_get_target(cr);
    unsigned char* tgt_data = cairo_image_surface_get_data(target_surface);
    int tgt_width = cairo_image_surface_get_width(target_surface);
    int tgt_height = cairo_image_surface_get_height(target_surface);
    int tgt_stride = cairo_image_surface_get_stride(target_surface);

    double x0 = matrix.xx * 0 + matrix.xy * 0 + matrix.x0; 
    double y0 = matrix.yx * 0 + matrix.yy * 0 + matrix.y0;

    double x1 = matrix.xx * 1 + matrix.xy * 1 + matrix.x0; 
    double y1 = matrix.yx * 1 + matrix.yy * 1 + matrix.y0;

    int last_tgt_px = -1;
    int last_tgt_py = -1;

    int sign_x = (x1 - x0) > 0 ? 1 : -1;
    int sign_y = (y1 - y0) > 0 ? 1 : -1;
    std::vector<std::pair<int, int>> offsets = {
        {-sign_x, 0},  // 左边
        {-sign_x, -sign_y},  // 左上
        {0, -sign_y},    // 上边
        {0,0},

        {-2*sign_x, 0},  // 左2
        {-2*sign_x, -sign_y},  // 左2上
        {-2*sign_x, -2*sign_y},  // 左2上2
        {-sign_x, -2*sign_y},    // 左1上2
        {0, -2*sign_y}    // 上2
    };

    // 遍历源图像的每个像素
    for (int src_y = 0; src_y < src_height; ++src_y) {
        for (int src_x = 0; src_x < src_width; ++src_x) {

          // 获取源像素值
          unsigned char* src_pixel = src_data + src_y * src_stride + src_x * 4; // ARGB format
          const unsigned char src_a = src_pixel[3]; // Alpha
          const unsigned char src_r = src_pixel[2]; // Red

          // 使用变换矩阵手动计算目标坐标
          int tgt_px = matrix.xx * src_x + matrix.xy * src_y + matrix.x0 + 0.5; // x' = xx * x + xy * y + x0
          int tgt_py = matrix.yx * src_x + matrix.yy * src_y + matrix.y0 + 0.5; // y' = yx * x + yy * y + y0

          int add_size = offsets.size() - 5;
          if(std::abs(tgt_px - last_tgt_px) == 3 || std::abs(tgt_py - last_tgt_py) == 3) {
            add_size = offsets.size();
          }
            
          if(std::abs(tgt_px - last_tgt_px) != 3)
            last_tgt_px = tgt_px;
          last_tgt_py = tgt_py;

          for(int i = 0; i < add_size; i++) {

            int temp_x = tgt_px + offsets[i].first;
            int temp_y = tgt_py + offsets[i].second;

            // 检查目标坐标是否在范围内（额外检查以确保安全）
            if (temp_x < 0 || temp_x >= tgt_width || temp_y < 0 || temp_y >= tgt_height) {
                continue;
            }

            //是否清楚被占用数据
            int dy = 0;
            int dx = 0;
            if(robot_position.size() == 4) {
              dy = (tgt_height - tgt_py) - (int)robot_position[3];
              dx = tgt_px - (int)robot_position[2];
            }
            int dist = dy*dy + dx*dx;

            // 获取目标像素地址
            unsigned char* tgt_pixel = tgt_data + temp_y * tgt_stride + temp_x * 4;

            //未知区域
            if(src_a == 0 && src_r == 0) {
              // if(tgt_pixel[1] == 0)
              //   tgt_pixel[1] = 0;
            }

            //被占用
            else if(src_a > 105 && src_r == 0) {
              tgt_pixel[3] = src_a;
              tgt_pixel[2] = src_r;
              tgt_pixel[1] = 255;
            }

            //介于被占用
            else if(src_a > 12 && src_a <= 105 && src_r == 0) {
              // tgt_pixel[3] = 0;
              // tgt_pixel[2] = 100;
              // tgt_pixel[1] = 255;
            }

            //空闲 
            else if(src_a == 0 && src_r > 50) {

              // 该像素坐标已被占用，根据机器人当前位置的判断是否清除该点
              if(tgt_pixel[2] == 0 && tgt_pixel[3] > 50) {}

              //包括未知
              else {
                tgt_pixel[3] = src_a;
                tgt_pixel[2] = src_r;                
              }
              
              tgt_pixel[1] = 255;
            }

            //介于空闲 src_a == 0 && src_r <= 50
            else {
              if(tgt_pixel[3] == 0 && tgt_pixel[2] == 0) {
                tgt_pixel[3] = src_a;
                tgt_pixel[2] = 45;    
                tgt_pixel[1] = 255;        
              }     
            }

            if(dist <= 25) {
              if(tgt_pixel[2] == 0 && tgt_pixel[3] > 30) {
                std::pair<int, int> newPair = {src_x, src_y};
                submap_id_occ_[submap_id].insert(newPair); 
              }
            }

            //在清除区域内
            Point p = {tgt_px,tgt_height - tgt_py};
            bool is_in = IsPointInRectangle(rect_, p);
            if(can_clear_ && is_in) {
              if(tgt_pixel[2] == 0 && tgt_pixel[3] > 30) {

                Eigen::Matrix2d A;
                A << final_submap_offset_.xx, final_submap_offset_.xy,
                    final_submap_offset_.yx, final_submap_offset_.yy;

                Eigen::Vector2d b;
                b << temp_x - final_submap_offset_.x0,
                    temp_y - final_submap_offset_.y0;

                Eigen::Vector2d X = A.inverse() * b;

                // int src_y_temp = (-temp_x + final_submap_offset_.x) / 2 + 0.5;
                // int src_x_temp = ( - final_submap_offset_.y) / 2 + 0.5;

                int src_y_temp = X(1) + 0.5;
                int src_x_temp = X(0) + 0.5;

                if (src_x_temp >= 0 && src_x_temp < final_submap_src_width_ && src_y_temp >= 0 && src_y_temp < final_submap_src_height_) {
                  unsigned char* final_submap_src_pixel = final_submap_src_data_ + src_y_temp * final_submap_src_stride_ + src_x_temp * 4;

                  if(final_submap_src_pixel[3] == 0 && final_submap_src_pixel[2] > 50) {
                    std::pair<int, int> newPair = {src_x, src_y};
                    submap_id_occ_[submap_id].insert(newPair);

                    // printf("11111111111  : %d,   %d,%d    %d,%d    %d,%d\r\n",submap_id,src_x,src_y,temp_x,temp_y,tgt_pixel[3],tgt_pixel[2]);
                  }
                }        
              }
            }

            tgt_pixel[0] = 0; // Blue
        }
     }
    }
    // 标记目标图像为脏数据，以确保它会被正确刷新
    cairo_surface_mark_dirty(target_surface);
}

void FillSubmapSlice(
    const ::cartographer::transform::Rigid3d& global_submap_pose,
    const ::cartographer::mapping::proto::Submap& proto,
    SubmapSlice* const submap_slice,
    mapping::ValueConversionTables* conversion_tables) {
  ::cartographer::mapping::proto::SubmapQuery::Response response;
  ::cartographer::transform::Rigid3d local_pose;
  if (proto.has_submap_3d()) {
    mapping::Submap3D submap(proto.submap_3d());
    local_pose = submap.local_pose();
    submap.ToResponseProto(global_submap_pose, &response);
  } else {
    ::cartographer::mapping::Submap2D submap(proto.submap_2d(),
                                             conversion_tables);
    local_pose = submap.local_pose();
    submap.ToResponseProto(global_submap_pose, &response);
  }
  submap_slice->pose = global_submap_pose;

  auto& texture_proto = response.textures(0);
  const SubmapTexture::Pixels pixels = UnpackTextureData(
      texture_proto.cells(), texture_proto.width(), texture_proto.height());
  submap_slice->width = texture_proto.width();
  submap_slice->height = texture_proto.height();
  submap_slice->resolution = texture_proto.resolution();
  submap_slice->slice_pose =
      ::cartographer::transform::ToRigid3(texture_proto.slice_pose());
  submap_slice->surface =
      DrawTexture(pixels.intensity, pixels.alpha, texture_proto.width(),
                  texture_proto.height(), &submap_slice->cairo_data);
}

void DeserializeAndFillSubmapSlices(
    ProtoStreamDeserializer* deserializer,
    std::map<mapping::SubmapId, SubmapSlice>* submap_slices,
    mapping::ValueConversionTables* conversion_tables) {
  std::map<mapping::SubmapId, transform::Rigid3d> submap_poses;
  for (const auto& trajectory : deserializer->pose_graph().trajectory()) {
    for (const auto& submap : trajectory.submap()) {
      submap_poses[mapping::SubmapId(trajectory.trajectory_id(),
                                     submap.submap_index())] =
          transform::ToRigid3(submap.pose());
    }
  }
  mapping::proto::SerializedData proto;
  while (deserializer->ReadNextSerializedData(&proto)) {
    if (proto.has_submap() &&
        (Has2DGrid(proto.submap()) || Has3DGrids(proto.submap()))) {
      const auto& submap = proto.submap();
      const mapping::SubmapId id{submap.submap_id().trajectory_id(),
                                 submap.submap_id().submap_index()};
      FillSubmapSlice(submap_poses.at(id), submap, &(*submap_slices)[id],
                      conversion_tables);
    }
  }
}

SubmapTexture::Pixels UnpackTextureData(const std::string& compressed_cells,
                                        const int width, const int height) {
  SubmapTexture::Pixels pixels;
  std::string cells;
  ::cartographer::common::FastGunzipString(compressed_cells, &cells);
  const int num_pixels = width * height;
  CHECK_EQ(cells.size(), 2 * num_pixels);
  pixels.intensity.reserve(num_pixels);
  pixels.alpha.reserve(num_pixels);
  for (int i = 0; i < height; ++i) {
    for (int j = 0; j < width; ++j) {
      pixels.intensity.push_back(cells[(i * width + j) * 2]);
      pixels.alpha.push_back(cells[(i * width + j) * 2 + 1]);
    }
  }
  return pixels;
}

UniqueCairoSurfacePtr DrawTexture(const std::vector<char>& intensity,
                                  const std::vector<char>& alpha,
                                  const int width, const int height,
                                  std::vector<uint32_t>* const cairo_data) {
  CHECK(cairo_data->empty());

  // Properly dealing with a non-common stride would make this code much more
  // complicated. Let's check that it is not needed.
  const int expected_stride = 4 * width;
  CHECK_EQ(expected_stride, cairo_format_stride_for_width(kCairoFormat, width));
  for (size_t i = 0; i < intensity.size(); ++i) {
    // We use the red channel to track intensity information. The green
    // channel we use to track if a cell was ever observed.
    const uint8_t intensity_value = intensity.at(i);
    const uint8_t alpha_value = alpha.at(i);
    const uint8_t observed =
        (intensity_value == 0 && alpha_value == 0) ? 0 : 255;
    cairo_data->push_back((alpha_value << 24) | (intensity_value << 16) |
                          (observed << 8) | 0);
  }

  auto surface = MakeUniqueCairoSurfacePtr(cairo_image_surface_create_for_data(
      reinterpret_cast<unsigned char*>(cairo_data->data()), kCairoFormat, width,
      height, expected_stride));
  CHECK_EQ(cairo_surface_status(surface.get()), CAIRO_STATUS_SUCCESS)
      << cairo_status_to_string(cairo_surface_status(surface.get()));
  return surface;
}

}  // namespace io
}  // namespace cartographer
