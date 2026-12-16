^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for AI Worker Data Factory
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.5.1.df1 (2026-12-16)
----------------------
* Set the Docker Compose image to robotis/ai-worker:2.5.1.df1 based on AI Worker 2.5.1
* Default avatar_bringup and the Cyclo Manager agent to A2 when no leader type is specified
* Launch ffw_a2_leader_data_factory_ai.launch.py with the Data Factory controller settings and foot switch for A2
* Preserve the standard launch files for explicitly selected A1 and LG2 leaders
* Build AMD64 and ARM64 images after each PR merge into data-factory
* Publish the tag from docker-compose.yml after both builds succeed and leave the official latest tag unchanged
* Contributors: Hyungyu Kim
