# Third-party code

* **DBL-GNG** - the implementation in `dbl_gng_planner` follows C. Z. Siow, A. A. Saputra, T. Obo and N. Kubota,
  *Mathematics* 12(12):1909, 2024, and the reference code <https://github.com/CornerSiow/DBL-GNG> (MIT License, Copyright (c) 2024 Corner Siow).
* **nav2_social_costmap_plugin** - MIT License; see the `LICENSE` and `README.md` inside the package.
* **people / people_msgs** - not included; obtain from <https://github.com/wg-perception/people> (BSD).
* **Furniture models** in `dunia_lobby/models` - downloaded from Gazebo Fuel, owner OpenRobotics (`https://fuel.gazebosim.org/1.0/OpenRobotics/models/<name>`).
  Author names, where given, are in each `model.config`.

| Models | License |
|---|---|
| Armchair, CoffeeTable, NurseDesk, Sofa, TrashBin, VendingMachine, VisitorChair | [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) |
| Bookshelf, FoodCourtBenchLong, FoodCourtTable1 | [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/) |

* **Pedestrian animations** `walk_inplace.dae` and `talk_inplace.dae` - modified from `walk.dae` and `talk_a.dae` shipped with Gazebo 11
  (Apache License 2.0). The modification locks the horizontal root translation; see `dunia_lobby/buat_walk_inplace.py`.
