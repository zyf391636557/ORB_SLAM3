// Verify the on-disk binary vocabulary can be loaded by the SLAM vocabulary class.
#include <iostream>

#include "ORBVocabulary.h"

int main(int argc, char **argv)
{
    if(argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " ORBvoc.bin" << std::endl;
        return 1;
    }
    ORB_SLAM3::ORBVocabulary vocabulary;
    if(!vocabulary.loadFromBinaryFile(argv[1]) || vocabulary.empty())
    {
        std::cerr << "Invalid binary vocabulary: " << argv[1] << std::endl;
        return 1;
    }
    std::cout << "Binary vocabulary loaded: " << vocabulary.size()
              << " words, k=" << vocabulary.getBranchingFactor()
              << ", L=" << vocabulary.getDepthLevels() << std::endl;
    return 0;
}
