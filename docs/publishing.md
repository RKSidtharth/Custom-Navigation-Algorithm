> Historical Day 1 notes for the former repository name. The current publication target is RKSidtharth/Custom-Navigation-Algorithm.

# Publish under RKSidtharth

From the directory containing the downloaded Git bundle:

```bash
git clone Adaptive-Navigation-Algorithm-Lab.bundle Adaptive-Navigation-Algorithm-Lab
cd Adaptive-Navigation-Algorithm-Lab
git log --oneline
git status --short
git remote rename origin bundle-source
gh auth login --hostname github.com --git-protocol https --web
gh auth setup-git
gh api user --jq .login
gh repo view RKSidtharth/Adaptive-Navigation-Algorithm-Lab
```

Continue with repository creation only if the account is RKSidtharth
and the authenticated lookup confirms there is no repository. If the
repository exists, inspect its visibility and history before proposing
any import. If lookup fails for another reason, resolve that error first.
Never use a force push to import this history.

```bash
gh repo create RKSidtharth/Adaptive-Navigation-Algorithm-Lab --public \
  --source=. --remote=origin --push \
  --description "Classical and adaptive path-planning research for mobile robots, with benchmarking, visualization and ROS 2 simulation."
gh repo edit RKSidtharth/Adaptive-Navigation-Algorithm-Lab \
  --add-topic robotics,autonomous-navigation,path-planning,astar,dijkstra,rrt,rrt-star,ros2,gazebo,motion-planning,python,algorithm-research
gh repo view RKSidtharth/Adaptive-Navigation-Algorithm-Lab --json url,visibility,defaultBranchRef
git ls-remote origin refs/heads/main
git rev-parse HEAD
```

After verifying the public visibility, matching commit IDs and Day 1
acceptance criteria, create and verify the remote tag.

```bash
git tag -a day-1-algorithm-engine -m "Day 1 classical algorithm engine"
git push origin day-1-algorithm-engine
git ls-remote --tags origin day-1-algorithm-engine
```

[GitHub CLI authentication](https://cli.github.com/manual/gh_auth_login) · [Repository creation](https://cli.github.com/manual/gh_repo_create)
