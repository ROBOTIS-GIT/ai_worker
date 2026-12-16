# Data Factory image releases

[Publish Data Factory image](../.github/workflows/data-factory-docker-publish.yml)
uses the same [docker-compose.yml](docker-compose.yml) as `docker/container.sh`.
Set the image tag in `services.ai_worker.image` on the `data-factory` branch.
The Docker Hub repository `robotis/ai-worker` is public. Anyone can pull these images.
Keep site credentials, recordings and private configuration out of the repository and build context.

## Leader bringup

`avatar_bringup` defaults to A2. Both the default and an explicit `a2` selection
launch `ffw_a2_leader_data_factory_ai.launch.py`. Explicit `a1` and `lg2` selections
keep their standard launch files.

The Cyclo Manager agent writes `/run/leader_type` before the service starts.
Both Dockerfiles [patch the agent](patches/avatar-default-a2.patch) so requests
that omit `robot_type` use the same A2 default as the service script.
Rebuild the image and recreate the container to apply changes to either component.

## Set up the first release

1. Create the remote `data-factory` branch at the chosen `main` commit before adding the Data Factory files.
2. Confirm that GitHub Actions can use the existing `DOCKERHUB_USERNAME` and
   `DOCKERHUB_TOKEN` secrets with push access to `robotis/ai-worker`.
3. Open a PR from a branch in the same repository into `data-factory` with the workflow,
   Dockerfiles and initial Compose pin `robotis/ai-worker:2.5.1.df1`.
   Merge the PR to publish the first image.

## Publish on every merge

Every PR merged into `data-factory` publishes the tag in the merged Compose file.
Opening, updating or closing a PR without merging and pushing directly to the branch
do not publish images. GitHub queues releases so that builds for separate merges
run one at a time. Each Dockerfile clones the latest commit on the remote
`data-factory` branch with `--depth 1`. The AMD64 and ARM64 builds run in parallel
and may pick up different commits if the branch advances between clones.
Both builds must succeed before the workflow updates the multi-platform tag.
For local builds, pass `--no-cache` to refresh the clone as the workflow does.

- Leave `2.5.1.df1` in place to refresh that tag on every merge, including code-only changes.
- Change it to `2.5.1.df2` when you want to keep the previous tag available for rollback.
- Use a `.df` tag in `robotis/ai-worker`. The official `latest` and standard release tags
  stay separate. The workflow does not create Git tags or GitHub Releases.

Check the image digest in the workflow summary before rolling out the image.
Publishing to Docker Hub leaves running robots unchanged until they pull and recreate the container.

Check the configured image and its published manifest from the repository root.

```sh
image=$(docker compose -f docker/docker-compose.yml config --images ai_worker)
docker buildx imagetools inspect "$image"
```

## Use a published image

On a provisioned robot, use the existing launcher while the robot is idle.
Compose mounts the host checkout at `/root/ros2_ws/src/ai_worker/`, hiding the image's
source directory. Keep the host checkout on `data-factory` and align it with the
intended deployment. Pulling the image alone does not update the mounted files.

```sh
./docker/container.sh start
```

Re-running an older workflow rebuilds its Compose tag with the current branch source.
For rollback, record both the image digest and the host checkout revision before updating a robot.
