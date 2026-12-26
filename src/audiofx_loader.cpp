#include "comb_audiofx/audiofx_loader.hpp"

namespace comb_audiofx
{
  AudioFxLoader::AudioFxLoader(ros::NodeHandle* nh, ros::NodeHandle* nh_param)
  {
    audiofx_ = new AudioFX(nh, nh_param);
  }

}//end namespace comb_audiofx

int main(int argc, char **argv)
{
  ros::init(argc, argv, "audio_effects_loader");

  ros::NodeHandle nh(""), nh_param("~");
  comb_audiofx::AudioFxLoader audio_fx_loader(&nh, &nh_param);

  ros::spin();

  return EXIT_SUCCESS;
}