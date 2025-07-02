/*! 
 * @file save_file.cpp
 * @brief Save log data
 * 
 * This file is a copy of Cheetah-Software "save_file.cpp".
 * https://github.com/mit-biomimetics/Cheetah-Software.git
 * 
 * Licensed under the MIT License. See LICENSE file for details.
 * Modifications may have been made.
 */

 #include "save_file.h"

template <typename T>
SaveFileManager<T>::SaveFileManager(const std::string fileName, const std::string folderName)
  :file_name(fileName),
   folder_name(folderName) {
  create_folder();
  cleaning_file();
  savefile.open(full_ret_file.c_str(), std::ios::app);
}

template <typename T>
void SaveFileManager<T>::cleaning_file() {
  full_ret_file = THIS_PROJECT + folder_name + file_name;
  full_ret_file += ".csv";

  std::list<std::string>::iterator iter = std::find(
      gs_fileName_string.begin(), gs_fileName_string.end(), full_ret_file);
  if (gs_fileName_string.end() == iter) {
    gs_fileName_string.push_back(full_ret_file);
    remove(full_ret_file.c_str());
  }
}

template <typename T>
void SaveFileManager<T>::create_folder() {
  std::string full_path = THIS_PROJECT + folder_name;

  if (mkdir(full_path.c_str(), S_IRWXU | S_IRWXG | S_IROTH | S_IXOTH) == -1) {
    if (errno == EEXIST) {
      // alredy exists
      // printf("%s is already exist\n", full_path.c_str());
    } else {
      // something else
      std::cout << "cannot create session name folder error:" << strerror(errno)
                << std::endl;
      exit(0);
    }
  }
}

template <typename T>
void SaveFileManager<T>::saveVector(const DVec<T>& _vec) {
  for (int i(0); i < _vec.rows(); ++i) {
    savefile << _vec(i) << "\t";
  }
  // savefile << "\n";
  savefile.flush();
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec2<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec3<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec4<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec6<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec7<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const Vec14<T>& _vec) {
  saveVector((DVec<T>)_vec);
}

template <typename T>
void SaveFileManager<T>::saveVector(const std::vector<T>& _vec) {
  for (unsigned int i(0); i < _vec.size(); ++i) {
    savefile << _vec[i] << "\t";
  }
  // savefile << "\n";
  savefile.flush();
}

template <typename T>
void SaveFileManager<T>::saveVectorCSV(const std::vector<T>& _vec) {
  for (unsigned int i(0); i < _vec.size(); ++i) {
    savefile << _vec[i] << ",";
  }
  // savefile << "\n";
  savefile.flush();
}

template <typename T>
void SaveFileManager<T>::saveVector(T* _vec, int size) {
  for (int i(0); i < size; ++i) {
    savefile << _vec[i] << "\t";
  }
  // savefile << "\n";
  savefile.flush();
}

template <typename T>
void SaveFileManager<T>::saveValue(T _value) {
  // savefile << _value << "\n";
  savefile << _value << "\t";
  savefile.flush();
}

template <typename T>
void SaveFileManager<T>::saveValue(std::string _value) {
  savefile << _value << "\n";   // change to a newline
  savefile.flush();
}

template class SaveFileManager<double>;
