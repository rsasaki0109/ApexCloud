#include <apexcloud/parallel/parallel.hpp>
#include <atomic>
#include <stdexcept>
#include <vector>
int main() {
  std::vector<int> values(1001);
  apexcloud::parallel_for(values.size(),[&](std::size_t i){values[i]=static_cast<int>(i*i);},7);
  for(std::size_t i=0;i<values.size();++i)
    if(values[i]!=static_cast<int>(i*i))throw std::runtime_error("missing parallel iteration");
  apexcloud::parallel_for(0,[](std::size_t){throw std::runtime_error("called empty range");},0);
  bool threw=false;
  try {apexcloud::parallel_for(100,[](std::size_t i){if(i==42)throw std::logic_error("worker");},3);}
  catch(const std::logic_error&){threw=true;}
  if(!threw)throw std::runtime_error("worker error not propagated");
}
