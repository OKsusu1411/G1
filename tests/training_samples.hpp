// Reader for tests/data/o2_samples.bin: 300 steps recorded from the training environment (not published).
#ifndef G1_TRAINING_SAMPLES_HPP
#define G1_TRAINING_SAMPLES_HPP
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

struct TrainingSamples {
  int rows = 0;
  std::vector<std::string> joints;  // order of q, dq, target
  struct Field {
    int cols = 0;
    std::vector<float> data;
    const float* row(int k) const { return data.data() + static_cast<size_t>(k) * cols; }
  };
  std::map<std::string, Field> f;
  const Field& operator[](const std::string& k) const { return f.at(k); }

  static TrainingSamples load(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path);
    TrainingSamples s;
    std::string line, tag;
    std::getline(in, line);
    std::istringstream(line) >> tag >> s.rows;
    if (tag != "G1O2" || s.rows <= 0) throw std::runtime_error("bad sample file");
    std::getline(in, line);
    std::stringstream names(line.substr(line.find(' ') + 1));
    for (std::string n; std::getline(names, n, ',');) s.joints.push_back(n);
    std::vector<std::string> order;
    while (std::getline(in, line) && line != "END") {
      std::istringstream ls(line);
      int cols = 0;
      ls >> tag >> cols;
      s.f[tag].cols = cols;
      order.push_back(tag);
    }
    for (const auto& k : order) {
      auto& fld = s.f[k];
      fld.data.resize(static_cast<size_t>(s.rows) * fld.cols);
      in.read(reinterpret_cast<char*>(fld.data.data()), static_cast<std::streamsize>(fld.data.size() * sizeof(float)));
      if (!in) throw std::runtime_error("truncated sample file at " + k);
    }
    return s;
  }
};

#endif  // G1_TRAINING_SAMPLES_HPP
