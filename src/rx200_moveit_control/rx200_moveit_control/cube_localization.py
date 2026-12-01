from interbotix_perception_msgs.srv import ClusterInfoArray

class CubeLocalization:
    def __init__(self, node):
        self.node = node

        self.cluster_client = self.node.create_client(ClusterInfoArray, '/pc_filter/get_cluster_positions')

        self.node.get_logger().info("Initializing cube localization service client")

    def request_clusters(self):
        if not self.cluster_client.service_is_ready():
            self.node.get_logger().warning("Cluster service is not ready yet")
            return

        request = ClusterInfoArray.Request()

        future = self.cluster_client.call_async(request)

        future.add_done_callback(self.cluster_callback)

    def cluster_callback(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.node.get_logger().error(f"Request failed: {error}")
            return

        clusters = response.clusters

        if not clusters:
            self.node.get_logger().warning("No clusters found")
            return

        self.node.get_logger().info(f"Found {len(clusters)} clusters")

        for cluster in clusters:
            self.node.get_logger().info(str(cluster))
