# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

# If CMAKE_DISABLE_SOURCE_CHANGES is set to true and the source directory is an
# existing directory in our source tree, calling file(MAKE_DIRECTORY) on it
# would cause a fatal error, even though it would be a no-op.
if(NOT EXISTS "D:/ESP_IDF/esp_idf/.espressif/v5.4.3/esp-idf/components/bootloader/subproject")
  file(MAKE_DIRECTORY "D:/ESP_IDF/esp_idf/.espressif/v5.4.3/esp-idf/components/bootloader/subproject")
endif()
file(MAKE_DIRECTORY
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader"
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix"
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/tmp"
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/src/bootloader-stamp"
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/src"
  "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/src/bootloader-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/src/bootloader-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "D:/SPKT_HCMUTE_22-26/DoAnTotNghiep_25-26/ThietBi_ECG/IoTvision_ECG-main/IoTvision_ECG-main/ECG_Device_Test5_Final/build/bootloader-prefix/src/bootloader-stamp${cfgdir}") # cfgdir has leading slash
endif()
