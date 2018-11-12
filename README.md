# calirad
-----

This ROS toolbox is an implementation of trackig-based calibration  accompanying the [Spatio-Temporal Multisensor Calibration based on Gaussian Processes Target Tracking](https://lamor.fer.hr/images/50020776/Persic2019.pdf) paper (submitted to ICRA 2019). 

The toolbox currently only supports extrinsic calibration. 
Temporal calibration based on Gaussian Processes implemented by [ESGPR](bitbucket.org/unizg-fer-lamor/esgpr) library 
is coming soon. Estimated date of arrival is end of November 2018.
Matlab implementation of the algorithm is already available upon request.

-----

#### PREREQUISITES

##### [Ceres](http://ceres-solver.org/)
[Installation instructions](http://ceres-solver.org/installation.html)
##### [Eigen](http://eigen.tuxfamily.org/index.php?title=Main_Page)
Install with:
```
sudo apt install libeigen3-dev
```
##### [ROS](http://www.ros.org/)


#### TO DO

* include Gaussian process based correspondence matching and temporal calibration.

-----

#### CITING

If you use calirad in an academic context, please cite the following publication:

```
@article{Persic18preprint,
  author    = {Juraj Persic and Luka Petrovic and Ivan Markovic and Ivan Petrovic},
  title     = {Spatio-Temporal Multisensor Calibration based on Gaussian Processes Target Tracking},
  year      = {2018},
  url       = {https://lamor.fer.hr/images/50020776/Persic2019.pdf}
}
```
-----

#### CONTRIBUTORS
Juraj Peršić and Luka Petrović who are with the [Laboratory for Autonomous Systems and Mobile Robotics (LAMOR)](https://lamor.fer.hr).

This work has been supported by the European Regional Development Fund under the project System for increased driving safety in public urban rail traffic (SafeTRAM). This research has also been carried out within the activities of the Centre of Research Excellence for Data Science and Cooperative Systems supported by the Ministry of Science and Education of the Republic of Croatia.

-----
#### LICENSE

calirad is released under the GPLv3 license, reproduced in the file [LICENSE.txt](https://bitbucket.org/unizg-fer-lamor/calirad/src/master/LICENSE.txt) in the directory.

#### COMPATIBILITY

The toolbox is developed and tested under Ubuntu 18.04 and ROS Melodic.
