#!/usr/bin/env python3
import os
import shutil
import threading
from openpilot.system.swaglog import cloudlog
from openpilot.selfdrive.loggerd.config import ROOT, get_available_bytes, get_available_percent
from openpilot.selfdrive.loggerd.uploader import listdir_by_creation

MIN_BYTES = 5 * 1024 * 1024 * 1024
MIN_PERCENT = 10

DELETE_LAST = ['boot', 'crash']
# dp - the videos go first, oldest drive first: the logs beside them are small and are the data kept for fitting
# the car's steering. Whole directories are removed only once no video is left
VIDEO_EXTENSIONS = ('.ts', '.hevc')


def delete_oldest_videos(dirs):
  for delete_dir in dirs:
    delete_path = os.path.join(ROOT, delete_dir)
    try:
      names = os.listdir(delete_path)
    except OSError:
      continue
    videos = [name for name in names if name.endswith(VIDEO_EXTENSIONS)]
    if not videos or any(name.endswith(".lock") for name in names):
      continue
    try:
      cloudlog.info(f"deleting videos in {delete_path}")
      for name in videos:
        os.remove(os.path.join(delete_path, name))
      return True
    except OSError:
      cloudlog.exception(f"issue deleting videos in {delete_path}")
  return False


def deleter_thread(exit_event):
  while not exit_event.is_set():
    out_of_bytes = get_available_bytes(default=MIN_BYTES + 1) < MIN_BYTES
    out_of_percent = get_available_percent(default=MIN_PERCENT + 1) < MIN_PERCENT

    if out_of_percent or out_of_bytes:
      # remove the earliest directory we can
      dirs = sorted(listdir_by_creation(ROOT), key=lambda x: x in DELETE_LAST)
      if delete_oldest_videos(dirs):
        exit_event.wait(.1)
        continue
      for delete_dir in dirs:
        delete_path = os.path.join(ROOT, delete_dir)

        if any(name.endswith(".lock") for name in os.listdir(delete_path)):
          continue

        try:
          cloudlog.info(f"deleting {delete_path}")
          shutil.rmtree(delete_path)
          break
        except OSError:
          cloudlog.exception(f"issue deleting {delete_path}")
      exit_event.wait(.1)
    else:
      exit_event.wait(30)


def main():
  deleter_thread(threading.Event())


if __name__ == "__main__":
  main()
