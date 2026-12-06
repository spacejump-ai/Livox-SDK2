#ifndef HNDL_FOXCLOUD_H
#define HNDL_FOXCLOUD_H

#include "foxglove/PointCloud.pb.h" // foxglove

#define FOXCLOUD_CLASS foxglove::PointCloud


#include <vector>
namespace fox {

  class FoxglovePointCloudReader {
  public:

    void processPointCloud(const foxglove::PointCloud& pointcloud, std::vector<float>& points) {
      std::cout << "=== Foxglove PointCloud Message ===" << std::endl;

      // Print header information
      if (pointcloud.has_timestamp()) {
        std::cout << "Timestamp: " << pointcloud.timestamp().seconds()
          << "." << pointcloud.timestamp().nanos() << std::endl;
      }

      if (!pointcloud.frame_id().empty()) {
        std::cout << "Frame ID: " << pointcloud.frame_id() << std::endl;
      }

      // Print pose information
      if (pointcloud.has_pose()) {
        const auto& pose = pointcloud.pose();
        std::cout << "Pose - Position: ("
          << pose.position().x() << ", "
          << pose.position().y() << ", "
          << pose.position().z() << ")" << std::endl;
        std::cout << "Pose - Orientation: ("
          << pose.orientation().x() << ", "
          << pose.orientation().y() << ", "
          << pose.orientation().z() << ", "
          << pose.orientation().w() << ")" << std::endl;
      }

      // Print point count
      std::cout << "Number of points: " << pointcloud.point_stride() << std::endl;
      std::cout << "Point stride: " << pointcloud.point_stride() << std::endl;

      // Print field information
      std::cout << "Fields:" << std::endl;
      for (const auto& field : pointcloud.fields()) {
        std::cout << "  - " << field.name()
          << " (offset: " << field.offset()
          << ", type: " << getFieldTypeName(field.type())
          << ")" << std::endl;
      }

      // Extract and print some point data
      extractPointData(pointcloud, points);
    }

    void extractPointData(const foxglove::PointCloud& pointcloud, std::vector<float>& points) {
      const std::string& data = pointcloud.data();
      uint32_t point_stride = pointcloud.point_stride();

      if (data.empty() || point_stride == 0) {
        std::cout << "No point data available" << std::endl;
        return;
      }

      uint32_t num_points = data.size() / point_stride;
      std::cout << "Calculated number of points: " << num_points << std::endl;

      // Find X, Y, Z field offsets
      int x_offset = -1, y_offset = -1, z_offset = -1, i_offset = -1;

      for (const auto& field : pointcloud.fields()) {
        if (field.name() == "x") x_offset = field.offset();
        else if (field.name() == "y") y_offset = field.offset();
        else if (field.name() == "z") z_offset = field.offset();
        else if (field.name() == "intensity") i_offset = field.offset();
      }

      if (x_offset >= 0 && y_offset >= 0 && z_offset >= 0) {
        std::cout << "\nFirst 5000 points (x, y, z):" << std::endl;

        for (uint32_t i = 0; i < num_points; ++i) {
            const char* point_data = data.data() + (i * point_stride);

          float x = *reinterpret_cast<const float*>(point_data + x_offset);
          float y = *reinterpret_cast<const float*>(point_data + y_offset);
          float z = *reinterpret_cast<const float*>(point_data + z_offset);
          float inte = *reinterpret_cast<const float*>(point_data + i_offset);

          points.push_back(x);
          points.push_back(y);
          points.push_back(z);
          points.push_back(inte);
        }
      }
    }

    std::string getFieldTypeName(foxglove::PackedElementField_NumericType type) {
      switch (type) {
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_UINT8: return "UINT8";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_INT8: return "INT8";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_UINT16: return "UINT16";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_INT16: return "INT16";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_UINT32: return "UINT32";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_INT32: return "INT32";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_FLOAT32: return "FLOAT32";
      case foxglove::PackedElementField_NumericType::PackedElementField_NumericType_FLOAT64: return "FLOAT64";
      default: return "UNKNOWN";
      }
    }
  };

  template<typename T> T getPointValue(const char* data, int dataType, int index)
  {
    T retVal = 0;

    switch (dataType)
    {
    case 1:
    {
      int8_t value;
      std::memcpy(&value, data + index, sizeof(int8_t));
      retVal = (T)value;
      break;
    }
    case 2:
    {
      uint8_t value;
      std::memcpy(&value, data + index, sizeof(uint8_t));
      retVal = (T)value;
      break;
    }

    case 3:
    {
      int16_t value;
      std::memcpy(&value, data + index, sizeof(int16_t));
      retVal = (T)value;
      break;
    }

    case 4:
    {
      uint16_t value;
      std::memcpy(&value, data + index, sizeof(uint16_t));
      retVal = (T)value;
      break;
    }
    case 5:
    {
      int32_t value;
      std::memcpy(&value, data + index, sizeof(int32_t));
      retVal = (T)value;
      break;
    }
    case 6:
    {
      uint32_t value;
      std::memcpy(&value, data + index, sizeof(uint32_t));
      retVal = (T)value;
      break;
    }

    case 7:
    {
      float value;
      std::memcpy(&value, data + index, sizeof(float));
      retVal = value;
      break;
    }

    case 8:
    {
      double value;
      std::memcpy(&value, data + index, sizeof(double));
      retVal = (T)value;
      break;
    }
    }

    return retVal;
  }
  template int8_t getPointValue(const char* data, int dataType, int index);
  template uint8_t getPointValue(const char* data, int dataType, int index);
  template int16_t getPointValue(const char* data, int dataType, int index);
  template uint16_t getPointValue(const char* data, int dataType, int index);
  template int32_t getPointValue(const char* data, int dataType, int index);
  template uint32_t getPointValue(const char* data, int dataType, int index);
  template float getPointValue(const char* data, int dataType, int index);
  template double getPointValue(const char* data, int dataType, int index);

  /// <summary>
  /// Converts some selected point fields of a PointCloud2 object to a vector.
  /// </summary>
  /// <typeparam name="T">Type of the point fields to be saved in the vector.</typeparam>
  /// <param name="pointcloud">PointCloud2 object to extract the point fields.</param>
  /// <param name="points">Vector in which to write the point fields.</param>
  /// <param name="pointFieldNames">Vector of strings containing the names of the point fields to extract.</param>
  template<typename T> void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<T>& points, std::vector<std::string> pointFieldNames)
  {
    std::vector<foxglove::PackedElementField> fieldsToParse;

    int pointStep = pointcloud.point_stride();
    int pointCount = pointcloud.data().length()/pointcloud.point_stride();
    const char* data = pointcloud.data().c_str();

    for (const auto& fieldName : pointFieldNames)
    {
      for (const auto& field : pointcloud.fields())
      {
        if (field.name() == fieldName)
          fieldsToParse.push_back(field);
      }
    }

    if (fieldsToParse.size() != pointFieldNames.size())
    {
      return;
    }

    for (int i = 0; i < pointCount; ++i)
    {
      for (const auto& field : fieldsToParse)
      {
        int index = (i * pointStep) + field.offset();        // Points are extracted from the data using offset.
        T value = getPointValue<T>(data, field.type(), index);
        points.push_back(value);
      }
    }
  }
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<int8_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<uint8_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<int16_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<uint16_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<int32_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<uint32_t>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<float>& points, std::vector<std::string> pointFieldNames);
  template void getPointFields(const FOXCLOUD_CLASS& pointcloud, std::vector<double>& points, std::vector<std::string> pointFieldNames);
  
  /// <summary>
  /// Converts PointCloud2 x, y and z points to a vector. The vector will contain the values as follow: [x0, y0, z0, x1, y1, z1, x2, y2, z2, ... xn, yn, zn] 
  /// for a pointcloud with n points.
  /// </summary>
  /// <typeparam name="T">Type of the x, y and z values to be saved in the vector.</typeparam>
  /// <param name="pointcloud">PointCloud2 object to extract the points.</param>
  /// <param name="points">Vector in which to write the points.</param>
  template<typename T> void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<T>& points)
  {
    getPointFields(pointcloud, points, { "x", "y", "z", "intensity"});
  }
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<int8_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<uint8_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<int16_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<uint16_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<int32_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<uint32_t>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<float>& points);
  template void getPoints(const FOXCLOUD_CLASS& pointcloud, std::vector<double>& points);

  /// <summary>
  /// Sets the points from a vector to a PointCloud2 object. The fields from the data vector have to be precised in the pointFieldNames parameter and should 
  /// be written in a 1D vector where the data for each point are concatenated to each other: [x0, y0, z0, feature1_0, feature2_0, x1, y1, z1, 
  /// feature1_1, feature2_1, ... xn, yn, zn, feature1_n, feature2_n].
  /// </summary>
  /// <typeparam name="T">Type of the points to write to the PointCloud2 object.</typeparam>
  /// <param name="pointcloud">PointCloud2 object in which to write the points from the vector.</param>
  /// <param name="pointFieldNames">Vector containing the point fields names (ex: ["x", "y", "z", "feature1", "feature2", ...])</param>
  /// <param name="points">Vector containing the data to write to the PointCloud2 object.</param>
  template<typename T> void setPointCloud(FOXCLOUD_CLASS* pointcloud, std::vector<std::string> pointFieldNames, std::vector<T> points)
  {
    char fieldSizeUniform = sizeof(T);
    char pointFieldStride = pointFieldNames.size() * fieldSizeUniform; // (byte) --> #fields (s. below)

    for (long unsigned int i = 0; i < pointFieldNames.size(); i++)
    {
      foxglove::PackedElementField* field = pointcloud->add_fields();
      field->set_name(pointFieldNames[i]);
      field->set_offset(fieldSizeUniform * i);
      field->set_type(foxglove::PackedElementField_NumericType_FLOAT32);
    }

    int pointFieldCount = points.size(); // e.g. 1000 pts, 8 fields --> 8000
    int dataSize = pointFieldCount * fieldSizeUniform;
    char* bytes = (char*)malloc(dataSize);

    if (bytes != 0)
    {
      memcpy(bytes, points.data(), dataSize);
    }

    // 2do: timestamp
    // 2do: frame id
    // 2do: pose

    pointcloud->set_data(bytes, dataSize);
    pointcloud->set_point_stride(pointFieldStride); // # bytes/pt

    free(bytes);
  }

  template void setPointCloud(FOXCLOUD_CLASS* pointcloud, std::vector<std::string> pointFieldNames, std::vector<int> points);
  template void setPointCloud(FOXCLOUD_CLASS* pointcloud, std::vector<std::string> pointFieldNames, std::vector<float> points);
  template void setPointCloud(FOXCLOUD_CLASS* pointcloud, std::vector<std::string> pointFieldNames, std::vector<double> points);

  template<typename T>
  T getPointValue(const char* data, int index)
  {
    T value;
    std::memcpy(&value, data + index, sizeof(T));
    return value;
  }
  template int8_t getPointValue(const char* data, int index);
  template uint8_t getPointValue(const char* data, int index);
  template int16_t getPointValue(const char* data, int index);
  template uint16_t getPointValue(const char* data, int index);
  template int32_t getPointValue(const char* data, int index);
  template uint32_t getPointValue(const char* data, int index);
  template float getPointValue(const char* data, int index);
  template double getPointValue(const char* data, int index);

} // namespace fox

#endif // HNDL_FOXCLOUD_H
