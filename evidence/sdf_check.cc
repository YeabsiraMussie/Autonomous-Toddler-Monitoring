#include <iostream>
#include <sdf/sdf.hh>
int main(int argc, char** argv) {
  if (argc != 2) return 2;
  sdf::SDFPtr doc(new sdf::SDF);
  if (!sdf::init(doc) || !sdf::readFile(argv[1], doc)) return 1;
  std::cout << doc->Root()->ToString("");
}
