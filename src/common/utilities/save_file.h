/*! 
 * @file save_file.h
 * @brief Save log data
 * 
 * This file is a copy of Cheetah-Software "save_file.h".
 * https://github.com/mit-biomimetics/Cheetah-Software.git
 * 
 * Licensed under the MIT License. See LICENSE file for details.
 * Modifications may have been made.
 */

#ifndef SAVE_FILE_H
#define SAVE_FILE_H

#include "cppTypes.h"
#include <stdio.h>
#include <sys/stat.h>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <list>
#include <string>

template <typename T>
class SaveFileManager {
 public:
  SaveFileManager(const std::string fileName, const std::string folderName);
  ~SaveFileManager(){}

  void cleaning_file();
  void create_folder();  
  
  void saveVector(const DVec<T>& _vec);
  void saveVector(const Vec2<T>& _vec);
  void saveVector(const Vec3<T>& _vec);
  void saveVector(const Vec4<T>& _vec);
  void saveVector(const Vec6<T>& _vec);
  void saveVector(const Vec7<T>& _vec);
  void saveVector(const Vec14<T>& _vec);
  void saveVector(const std::vector<T>& _vec);
  void saveVectorCSV(const std::vector<T>& _vec);
  void saveVector(T* _vec, int size);
  void saveValue(std::string _value);
  void saveValue(T _value);

 private:
  std::string file_name, folder_name, full_ret_file;
  std::ofstream savefile;

  std::list<std::string> gs_fileName_string;  // global & static
};

#endif
